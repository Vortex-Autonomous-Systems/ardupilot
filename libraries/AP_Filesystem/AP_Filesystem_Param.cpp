/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
/*
  ArduPilot filesystem interface for parameters
 */

#include "AP_Filesystem_config.h"

#if AP_FILESYSTEM_PARAM_ENABLED

#include "AP_Filesystem.h"
#include "AP_Filesystem_Param.h"
#include <AP_Param/AP_Param.h>
#include <AP_Math/AP_Math.h>
#include <ctype.h>

#define PACKED_NAME "param.pck"

extern const AP_HAL::HAL& hal;

// QURT HAL already has a declaration of errno in errno.h
#if CONFIG_HAL_BOARD != HAL_BOARD_QURT
extern int errno;
#endif

int AP_Filesystem_Param::open(const char *fname, int flags, bool allow_absolute_path)
{
    if (!check_file_name(fname)) {
        errno = ENOENT;
        return -1;
    }
    bool read_only = ((flags & O_ACCMODE) == O_RDONLY);
#if !AP_FILESYSTEM_PARAM_UPLOAD_ENABLED
    if (!read_only) {
        // Vortex: this build has no upload of a parameter file
        errno = EROFS;
        return -1;
    }
#endif
    uint8_t idx;
    for (idx=0; idx<max_open_file; idx++) {
        if (!file[idx].open) {
            break;
        }
    }
    if (idx == max_open_file) {
        errno = ENFILE;
        return -1;
    }
    struct rfile &r = file[idx];
    if (read_only) {
        r.cursors = NEW_NOTHROW cursor[num_cursors];
        if (r.cursors == nullptr) {
            errno = ENOMEM;
            return -1;
        }
    }
    r.file_ofs = 0;
    r.open = true;
    r.with_defaults = false;
    r.start = 0;
    r.count = 0;
    r.read_size = 0;
    r.file_size = 0;
#if AP_FILESYSTEM_PARAM_UPLOAD_ENABLED
    r.writebuf = nullptr;
#endif
#if AP_FILESYSTEM_PARAM_HAVE_STORED
    r.stored = nullptr;
    r.num_stored = 0;
#endif
#if AP_FILESYSTEM_PARAM_UPLOAD_ENABLED
    if (!read_only) {
        // setup for upload
        r.writebuf = NEW_NOTHROW ExpandingString();
        if (r.writebuf == nullptr) {
            close(idx);
            errno = ENOMEM;
            return -1;
        }
    }
#endif

    /*
      allow for URI style arguments param.pck?start=N&count=C
     */
    const char *c = strchr(fname, '?');
#if !AP_FILESYSTEM_PARAM_HAVE_STORED
    if (c != nullptr && strstr(c, "stored=1") != nullptr) {
        // Vortex: this build does not have the saved values. The usual
        // list has the values that operate now
        goto failed;
    }
#endif
    while (c && *c) {
        c++;
        if (strncmp(c, "start=", 6) == 0) {
            uint32_t v = strtoul(c+6, nullptr, 10);
            if (v >= UINT16_MAX) {
                goto failed;
            }
            r.start = v;
            c += 6;
            c = strchr(c, '&');
            continue;
        }
        if (strncmp(c, "count=", 6) == 0) {
            uint32_t v = strtoul(c+6, nullptr, 10);
            if (v >= UINT16_MAX) {
                goto failed;
            }
            r.count = v;
            c += 6;
            c = strchr(c, '&');
            continue;
        }
#if AP_PARAM_DEFAULTS_ENABLED
        if (strncmp(c, "withdefaults=", 13) == 0) {
            uint32_t v = strtoul(c+13, nullptr, 10);
            if (v > 1) {
                goto failed;
            }
            r.with_defaults = v == 1;
            c += 13;
            c = strchr(c, '&');
            continue;
        }
#if AP_FILESYSTEM_PARAM_HAVE_STORED
        if (strncmp(c, "stored=", 7) == 0) {
            // Vortex: the saved values. Only for a read
            uint32_t v = strtoul(c+7, nullptr, 10);
            if (v > 1 || !read_only) {
                goto failed;
            }
            delete r.stored;
            r.stored = nullptr;
            if (v == 1) {
                r.stored = NEW_NOTHROW AP_Param::StoredIndex();
                if (r.stored == nullptr || !r.stored->init()) {
                    free_file(r);
                    errno = ENOMEM;
                    return -1;
                }
            }
            c += 7;
            c = strchr(c, '&');
            continue;
        }
#endif
#endif  // AP_PARAM_DEFAULTS_ENABLED
    }

    return idx;

failed:
    free_file(r);
    errno = EINVAL;
    return -1;
}

/*
  release the memory of an open file, and close it
 */
void AP_Filesystem_Param::free_file(struct rfile &r)
{
    delete [] r.cursors;
    r.cursors = nullptr;
#if AP_FILESYSTEM_PARAM_UPLOAD_ENABLED
    delete r.writebuf;
    r.writebuf = nullptr;
#endif
#if AP_FILESYSTEM_PARAM_HAVE_STORED
    delete r.stored;
    r.stored = nullptr;
#endif
    // the last step: a different thread can then use this place
    r.open = false;
}

int AP_Filesystem_Param::close(int fd)
{
    if (fd < 0 || fd >= max_open_file || !file[fd].open) {
        errno = EBADF;
        return -1;
    }
    struct rfile &r = file[fd];
    int ret = 0;
    int error = 0;
#if AP_FILESYSTEM_PARAM_UPLOAD_ENABLED
    bool not_saved = false;
    if (r.writebuf != nullptr && !finish_upload(r, not_saved)) {
        error = not_saved ? ENOSPC : EINVAL;
        ret = -1;
    }
#endif
    free_file(r);
    if (ret != 0) {
        errno = error;
    }
    return ret;
}

/*
  the first parameter of the file
 */
AP_Param *AP_Filesystem_Param::first_param(const struct rfile &r, struct cursor &c, enum ap_var_type &ptype, float &default_val)
{
#if AP_FILESYSTEM_PARAM_HAVE_STORED
    if (r.stored != nullptr) {
        // the first parameter is in each list
        c.usual_end = AP_Param::first(&c.usual, nullptr) == nullptr ||
                      AP_Param::next_scalar(&c.usual, nullptr) == nullptr;
    }
#endif
    return AP_Param::first(&c.token, &ptype, &default_val);
}

#if AP_FILESYSTEM_PARAM_HAVE_STORED
/*
  the next parameter of the file with stored=1. The file has each parameter
  of the usual list, and also each parameter of a function that is off, if
  the storage has it
 */
AP_Param *AP_Filesystem_Param::next_stored_param(const struct rfile &r, struct cursor &c, enum ap_var_type &ptype, float &default_val)
{
    AP_Param *ap;
    while ((ap = AP_Param::next_scalar(&c.token, &ptype, &default_val, false)) != nullptr) {
        if (!c.usual_end &&
            c.token.key == c.usual.key &&
            c.token.group_element == c.usual.group_element &&
            c.token.idx == c.usual.idx) {
            c.usual_end = AP_Param::next_scalar(&c.usual, nullptr) == nullptr;
            return ap;
        }
        if (r.stored->contains(c.token, ptype)) {
            return ap;
        }
    }
    return nullptr;
}
#endif  // AP_FILESYSTEM_PARAM_HAVE_STORED

/*
  the next parameter of the file
 */
AP_Param *AP_Filesystem_Param::next_param(const struct rfile &r, struct cursor &c, enum ap_var_type &ptype, float &default_val)
{
#if AP_FILESYSTEM_PARAM_HAVE_STORED
    if (r.stored != nullptr) {
        return next_stored_param(r, c, ptype, default_val);
    }
#endif
    return AP_Param::next_scalar(&c.token, &ptype, &default_val);
}

/*
  the count of all parameters that this file can have
 */
uint16_t AP_Filesystem_Param::count_params(struct rfile &r)
{
#if AP_FILESYSTEM_PARAM_HAVE_STORED
    if (r.stored != nullptr) {
        if (r.num_stored == 0) {
            struct cursor c {};
            enum ap_var_type ptype;
            float default_val;
            for (AP_Param *ap = first_param(r, c, ptype, default_val);
                 ap != nullptr;
                 ap = next_param(r, c, ptype, default_val)) {
                r.num_stored++;
            }
        }
        return r.num_stored;
    }
#endif
    return AP_Param::count_parameters();
}

/*
  packed format:
    file header:
      uint16_t magic = 0x671b or  0x671c for included default values
      uint16_t num_params
      uint16_t total_params

    per-parameter:

    uint8_t type:4;         // AP_Param type NONE=0, INT8=1, INT16=2, INT32=3, FLOAT=4
    uint8_t flags:4;        // bit 0: includes default value for this param
    uint8_t common_len:4;   // number of name bytes in common with previous entry, 0..15
    uint8_t name_len:4;     // non-common length of param name -1 (0..15)
    uint8_t name[name_len]; // name
    uint8_t data[];         // value, length given by variable type, data length doubled if default is included

    Any leading zero bytes after the header should be discarded as pad
    bytes. Pad bytes are used to ensure that a parameter data[] field
    does not cross a read packet boundary
 */

/*
  pack a single parameter. The buffer must be at least of size max_pack_len
 */
uint8_t AP_Filesystem_Param::pack_param(const struct rfile &r, struct cursor &c, uint8_t *buf)
{
    char name[AP_MAX_NAME_SIZE+1];
    name[AP_MAX_NAME_SIZE] = 0;
    enum ap_var_type ptype;
    AP_Param *ap;
    float default_val;

    if (c.token_ofs == 0) {
        c.idx = 0;
        ap = first_param(r, c, ptype, default_val);
        uint16_t idx = 0;
        while (idx < r.start && ap) {
            ap = next_param(r, c, ptype, default_val);
            idx++;
        }
    } else {
        c.idx++;
        ap = next_param(r, c, ptype, default_val);
    }
#if AP_FILESYSTEM_PARAM_HAVE_STORED
    const bool usual_list = r.stored == nullptr;
#else
    const bool usual_list = true;
#endif
    if (ap == nullptr || (r.count && c.idx >= r.count)) {
        if (usual_list && r.count == 0 && c.idx != AP_Param::count_parameters()) {
            // the parameter count is incorrect, invalidate so a
            // repeated param download avoids an error
            AP_Param::invalidate_count();
        }
        return 0;
    }
    ap->copy_name_token(c.token, name, AP_MAX_NAME_SIZE, true);

#if AP_FILESYSTEM_PARAM_HAVE_STORED
    // Vortex, with stored=1: the value of the storage, or the default if the
    // storage does not have the parameter
    alignas(4) uint8_t stored_value[4] {};
    if (!usual_list) {
        if (!r.stored->get(c.token, ptype, stored_value)) {
            AP_Param::set_value(ptype, stored_value, default_val);
        }
        ap = (AP_Param *)stored_value;
    }
#endif

    uint8_t common_len = 0;
    const char *last_name = c.last_name;
    const char *pname = name;
    while (*pname == *last_name && *pname) {
        common_len++;
        pname++;
        last_name++;
    }
    uint8_t name_len = strlen(pname);
    if (name_len == 0) {
        name_len = 1;
        common_len--;
        pname--;
    }
#if AP_PARAM_DEFAULTS_ENABLED
    const bool add_default = r.with_defaults && !is_equal(ap->cast_to_float(ptype), default_val);
#else
    const bool add_default = false;
#endif
    const uint8_t type_len = AP_Param::type_size(ptype);
    uint8_t packed_len = type_len + name_len + 2 + (add_default ? type_len : 0);
    const uint8_t flags = add_default;

    /*
      see if we need to add padding to ensure that a data field never
      crosses a block boundary. This ensures that re-reading a block
      won't get a corrupt value for a parameter
     */
    if (type_len > 1) {
        const uint32_t ofs = c.token_ofs + sizeof(struct header) + packed_len;
        const uint32_t ofs_mod = ofs % r.read_size;
        if (ofs_mod > 0 && ofs_mod < type_len) {
            const uint8_t pad = type_len - ofs_mod;
            memset(buf, 0, pad);
            buf += pad;
            packed_len += pad;
        }
    }

    buf[0] = uint8_t(ptype) | (flags<<4);
    buf[1] = common_len | ((name_len-1)<<4);
    memcpy(&buf[2], pname, name_len);
    memcpy(&buf[2+name_len], ap, type_len);
#if AP_PARAM_DEFAULTS_ENABLED
    if (add_default) {
        switch (ptype) {
            case AP_PARAM_NONE:
            case AP_PARAM_GROUP:
                // should never happen...
                break;
            case AP_PARAM_INT8: {
                const int32_t int8_default = default_val;
                memcpy(&buf[2+name_len+type_len], &int8_default, type_len);
                break;
            }
            case AP_PARAM_INT16: {
                const int16_t int16_default = default_val;
                memcpy(&buf[2+name_len+type_len], &int16_default, type_len);
                break;
            }
            case AP_PARAM_INT32: {
                const int32_t int32_default = default_val;
                memcpy(&buf[2+name_len+type_len], &int32_default, type_len);
                break;
            }
            case AP_PARAM_FLOAT:
            case AP_PARAM_VECTOR3F: {
                memcpy(&buf[2+name_len+type_len], &default_val, type_len);
                break;
            }
        }
    }
#endif

    strcpy(c.last_name, name);

    return packed_len;
}

/*
  seek the token to match file offset
 */
bool AP_Filesystem_Param::token_seek(const struct rfile &r, const uint32_t data_ofs, struct cursor &c)
{
    if (data_ofs == 0) {
        memset(&c, 0, sizeof(c));
        return true;
    }
    if (c.token_ofs > data_ofs) {
        memset(&c, 0, sizeof(c));
    }

    if (c.trailer_len > 0) {
        uint8_t n = MIN(c.trailer_len, data_ofs - c.token_ofs);
        if (n != c.trailer_len) {
            memmove(&c.trailer[0], &c.trailer[n], c.trailer_len - n);
        }
        c.trailer_len -= n;
        c.token_ofs += n;
    }
    
    while (data_ofs != c.token_ofs) {
        uint32_t available = data_ofs - c.token_ofs;
        uint8_t tbuf[max_pack_len];
        uint8_t len = pack_param(r, c, tbuf);
        if (len == 0) {
            // no more parameters
            break;
        }
        uint8_t n = MIN(len, available);
        if (len > available) {
            c.trailer_len = len - available;
            memcpy(c.trailer, &tbuf[n], c.trailer_len);
        }
        c.token_ofs += n;
    }
    return data_ofs == c.token_ofs;
}

int32_t AP_Filesystem_Param::read(int fd, void *buf, uint32_t count)
{
    if (fd < 0 || fd >= max_open_file || !file[fd].open) {
        errno = EBADF;
        return -1;
    }

    struct rfile &r = file[fd];
#if AP_FILESYSTEM_PARAM_UPLOAD_ENABLED
    if (r.writebuf != nullptr) {
        // no read on upload
        errno = EINVAL;
        return -1;
    }
#endif
    size_t header_total = 0;

    /*
      we only allow for a single read size. This ensures that pad
      bytes placed to avoid a data value crossing a block boundary in
      the ftp protocol do not change when filling in lost packets
     */
    if (r.read_size == 0 && count > 0) {
        r.read_size = count;
    }
    if (r.read_size != 0 && r.read_size != count) {
        errno = EINVAL;
        return -1;
    }

    if (r.file_size != 0) {
        // ensure we don't try to read past EOF
        if (r.file_ofs > r.file_size) {
            count = 0;
        } else {
            count = MIN(count, r.file_size - r.file_ofs);
        }
    }

    if (r.file_ofs < sizeof(struct header)) {
        struct header hdr;
        hdr.total_params = count_params(r);
        if (hdr.total_params <= r.start) {
            errno = EINVAL;
            return -1;
        }
        hdr.num_params = hdr.total_params - r.start;
        if (r.count > 0 && hdr.num_params > r.count) {
            hdr.num_params = r.count;
        }
        uint8_t n = MIN(sizeof(hdr) - r.file_ofs, count);
        if (r.with_defaults) {
            hdr.magic = pmagic_with_default;
        }
        const uint8_t *b = (const uint8_t *)&hdr;
        memcpy(buf, &b[r.file_ofs], n);
        count -= n;
        header_total += n;
        r.file_ofs += n;
        buf = (void *)(n + (const uint8_t *)buf);
        if (count == 0) {
            return header_total;
        }
    }

    uint32_t data_ofs = r.file_ofs - sizeof(struct header);
    uint8_t best_i = 0;
    uint32_t best_ofs = r.cursors[0].token_ofs;
    size_t total = 0;

    // find the first cursor that is positioned after the file offset
    for (uint8_t i=1; i<num_cursors; i++) {
        struct cursor &c = r.cursors[i];
        if (c.token_ofs >= data_ofs && c.token_ofs < best_ofs) {
            best_i = i;
            best_ofs = c.token_ofs;
        }
    }
    struct cursor &c = r.cursors[best_i];

    if (data_ofs != c.token_ofs) {
        if (!token_seek(r, data_ofs, c)) {
            // must be EOF
            return header_total;
        }
    }
    if (count == 0) {
        return header_total;
    }
    uint8_t *ubuf = (uint8_t *)buf;

    if (c.trailer_len > 0) {
        uint8_t n = MIN(c.trailer_len, count);
        memcpy(ubuf, c.trailer, n);
        count -= n;
        ubuf += n;
        if (n != c.trailer_len) {
            memmove(&c.trailer[0], &c.trailer[n], c.trailer_len - n);
        }
        c.trailer_len -= n;
        total += n;
        c.token_ofs += n;
    }

    while (count > 0) {
        uint8_t tbuf[max_pack_len];
        uint8_t len = pack_param(r, c, tbuf);
        if (len == 0) {
            // no more params, use this to trigger EOF in later reads
            const uint32_t size = r.file_ofs + total;
            if (r.file_size == 0) {
                r.file_size = size;
            } else {
                r.file_size = MIN(size, r.file_size);
            }
            break;
        }
        uint8_t n = MIN(len, count);
        if (len > count) {
            c.trailer_len = len - count;
            memcpy(c.trailer, &tbuf[count], c.trailer_len);
        }
        memcpy(ubuf, tbuf, n);
        count -= n;
        ubuf += n;
        total += n;
        c.token_ofs += n;
    }
    r.file_ofs += total;
    return total + header_total;
}

int32_t AP_Filesystem_Param::lseek(int fd, int32_t offset, int seek_from)
{
    if (fd < 0 || fd >= max_open_file || !file[fd].open) {
        errno = EBADF;
        return -1;
    }
    struct rfile &r = file[fd];
    switch (seek_from) {
    case SEEK_SET:
        r.file_ofs = offset;
        break;
    case SEEK_CUR:
        r.file_ofs += offset;
        break;
    case SEEK_END:
        errno = EINVAL;
        return -1;
    }
    return r.file_ofs;
}

int AP_Filesystem_Param::stat(const char *name, struct stat *stbuf)
{
    if (!check_file_name(name)) {
        errno = ENOENT;
        return -1;
    }
    memset(stbuf, 0, sizeof(*stbuf));
    // give size estimation to avoid needing to scan entire file
    stbuf->st_size = AP_Param::count_parameters() * 12;
    return 0;
}

/*
  check for the right file name
 */
bool AP_Filesystem_Param::check_file_name(const char *name)
{
    const uint8_t packed_len = strlen(PACKED_NAME);
    if (strncmp(name, PACKED_NAME, packed_len) == 0 &&
        (name[packed_len] == 0 || name[packed_len] == '?')) {
        return true;
    }
    return false;
}

#if AP_FILESYSTEM_PARAM_UPLOAD_ENABLED
/*
  support param upload
 */
int32_t AP_Filesystem_Param::write(int fd, const void *buf, uint32_t count)
{
    if (fd < 0 || fd >= max_open_file || !file[fd].open) {
        errno = EBADF;
        return -1;
    }
    struct rfile &r = file[fd];
    if (r.writebuf == nullptr) {
        errno = EBADF;
        return -1;
    }
    struct header hdr;
    if (r.file_ofs == 0 && count >= sizeof(hdr)) {
        // pre-expand the buffer to the full size when we get the header
        memcpy(&hdr, buf, sizeof(hdr));
        if (hdr.magic == pmagic) {
            const uint32_t flen = hdr.total_params;
            if (flen > r.writebuf->get_length()) {
                if (!r.writebuf->append(nullptr, flen - r.writebuf->get_length())) {
                    // not enough memory
                    return -1;
                }
            }
        }
    }
    if (r.file_ofs + count > r.writebuf->get_length()) {
        if (!r.writebuf->append(nullptr, r.file_ofs + count - r.writebuf->get_length())) {
            return -1;
        }
    }
    uint8_t *b = (uint8_t *)r.writebuf->get_writeable_string();
    memcpy(&b[r.file_ofs], buf, count);
    r.file_ofs += count;
    return count;
}

/*
  Vortex: true if the file has num_params complete parameters, each with a
  known type and a correct name length. b is the first byte after the header
 */
bool AP_Filesystem_Param::upload_is_complete(const uint8_t *b, uint32_t length, uint16_t num_params)
{
    for (uint16_t i=0; i<num_params; i++) {
        if (length < 2) {
            return false;
        }
        // the high 4 bits of the type are flags. An upload has none
        uint32_t item_len = 2 + (b[1]>>4)+1;
        switch (b[0]) {
        case AP_PARAM_INT8:
            item_len += 1;
            break;
        case AP_PARAM_INT16:
            item_len += 2;
            break;
        case AP_PARAM_INT32:
        case AP_PARAM_FLOAT:
            item_len += 4;
            break;
        default:
            return false;
        }
        if ((b[1]&0xF) + (b[1]>>4)+1 > AP_MAX_NAME_SIZE || length < item_len) {
            return false;
        }
        b += item_len;
        length -= item_len;
    }
    return true;
}

/*
  parse incoming parameters
 */
bool AP_Filesystem_Param::param_upload_parse(const rfile &r, bool &need_retry, bool &not_saved)
{
    need_retry = false;
    not_saved = false;

    const uint8_t *b = (const uint8_t *)r.writebuf->get_string();
    uint32_t length = r.writebuf->get_length();
    struct header hdr;
    if (length < sizeof(hdr)) {
        return false;
    }
    memcpy(&hdr, b, sizeof(hdr));
    if (hdr.magic != pmagic) {
        return false;
    }
    if (length != hdr.total_params) {
        return false;
    }
    b += sizeof(hdr);
    // Vortex: a file with an error changes no parameter
    if (!upload_is_complete(b, length - sizeof(hdr), hdr.num_params)) {
        return false;
    }

    char last_name[17] {};

    for (uint16_t i=0; i<hdr.num_params; i++) {
        enum ap_var_type ptype = (enum ap_var_type)(b[0]&0x0F);
        uint8_t flags = (enum ap_var_type)(b[0]>>4);
        if (flags != 0) {
            return false;
        }
        uint8_t common_len = b[1]&0xF;
        uint8_t name_len = (b[1]>>4)+1;
        if (common_len + name_len > 16) {
            return false;
        }
        char name[17];
        memcpy(name, last_name, common_len);
        memcpy(&name[common_len], &b[2], name_len);
        name[common_len+name_len] = 0;

        memcpy(last_name, name, sizeof(name));
        enum ap_var_type ptype2 = AP_PARAM_NONE;
        uint16_t flags2;

        b += 2 + name_len;

        // assume that this write to the Param filesystem is coming
        // via mavftp:
        AP_Param *p = AP_Param::find(name, &ptype2, &flags2);
        if (p == nullptr || !p->allow_set_via_mavlink(flags2)) {
            if (ptype == AP_PARAM_INT8) {
                b++;
            } else if (ptype == AP_PARAM_INT16) {
                b += 2;
            } else {
                b += 4;
            }
            continue;
        }

        /*
          if we are enabling a subsystem we need a small delay between
          parameters to allow main thread to perform any allocation of
          backends
        */
        bool need_delay = ((flags2 & AP_PARAM_FLAG_ENABLE) != 0 &&
                           ptype2 == AP_PARAM_INT8 &&
                           ((AP_Int8 *)p)->get() == 0);

        if (ptype == ptype2 && ptype == AP_PARAM_INT32) {
            // special handling of int32_t to preserve all bits
            int32_t v;
            memcpy(&v, b, sizeof(v));
            ((AP_Int32 *)p)->set(v);
            b += 4;
        } else if (ptype == AP_PARAM_INT8) {
            if (need_delay && b[0] == 0) {
                need_delay = false;
            }
            p->set_float((int8_t)b[0], ptype2);
            b += 1;
        } else if (ptype == AP_PARAM_INT16) {
            int16_t v;
            memcpy(&v, b, sizeof(v));
            p->set_float(float(v), ptype2);
            b += 2;
        } else if (ptype == AP_PARAM_INT32) {
            int32_t v;
            memcpy(&v, b, sizeof(v));
            p->set_float(float(v), ptype2);
            b += 4;
        } else if (ptype == AP_PARAM_FLOAT) {
            float v;
            memcpy(&v, b, sizeof(v));
            p->set_float(v, ptype2);
            b += 4;
        }

        if (!p->save_sync(false, false)) {
            // Vortex: the storage is full. The other names can have a place
            // in the storage, so the upload continues. The sender gets an
            // error at the end
            not_saved = true;
        }

        if (need_delay) {
            // let main thread have some time to init backends
            need_retry = true;
            hal.scheduler->delay(100);
        }
    }
    return true;
}


/*
  parse incoming parameters
 */
bool AP_Filesystem_Param::finish_upload(const rfile &r, bool &not_saved)
{
    uint8_t loops = 0;
    while (loops++ < 4) {
        bool need_retry;
        if (!param_upload_parse(r, need_retry, not_saved)) {
            not_saved = false;
            return false;
        }
        if (!need_retry) {
            break;
        }
    }
    return !not_saved;
}
#endif  // AP_FILESYSTEM_PARAM_UPLOAD_ENABLED

#endif  // AP_FILESYSTEM_PARAM_ENABLED
