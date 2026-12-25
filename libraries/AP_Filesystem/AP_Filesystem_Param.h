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

#pragma once

#include "AP_Filesystem_config.h"

#if AP_FILESYSTEM_PARAM_ENABLED

#include "AP_Filesystem_backend.h"
#include <AP_Common/ExpandingString.h>

#include <AP_Param/AP_Param.h>

// Vortex: @PARAM/param.pck?stored=1
#define AP_FILESYSTEM_PARAM_HAVE_STORED (AP_FILESYSTEM_PARAM_STORED_ENABLED && AP_PARAM_DEFAULTS_ENABLED)

class AP_Filesystem_Param : public AP_Filesystem_Backend
{
public:
    // functions that closely match the equivalent posix calls
    int open(const char *fname, int flags, bool allow_absolute_paths = false) override;
    int close(int fd) override;
    int32_t read(int fd, void *buf, uint32_t count) override;
    int32_t lseek(int fd, int32_t offset, int whence) override;
    int stat(const char *pathname, struct stat *stbuf) override;
#if AP_FILESYSTEM_PARAM_UPLOAD_ENABLED
    int32_t write(int fd, const void *buf, uint32_t count) override;
#endif

private:
    // we maintain two cursors per open file to minimise seeking
    // when filling in gaps
    static constexpr uint8_t num_cursors = 2;

    // only allow up to 4 files at a time
    static constexpr uint8_t max_open_file = 4;

    // maximum size of one packed parameter and default value
    static constexpr uint8_t max_pack_len = AP_MAX_NAME_SIZE + 2 + 4 + 4 + 3;

    // Support both protocol versions
    static constexpr uint16_t pmagic = 0x671b;
    static constexpr uint16_t pmagic_with_default = 0x671c;

    // header at front of the file
    struct header {
        uint16_t magic = pmagic;
        uint16_t num_params;
        uint16_t total_params; // for upload this is total file length
    };

    struct cursor {
        AP_Param::ParamToken token;
#if AP_FILESYSTEM_PARAM_HAVE_STORED
        // Vortex, with stored=1: the next parameter of the usual list. The
        // token above also goes through the functions that are off
        AP_Param::ParamToken usual;
        bool usual_end;
#endif
        uint32_t token_ofs;
        char last_name[AP_MAX_NAME_SIZE+1];
        uint8_t trailer_len;
        uint8_t trailer[max_pack_len];
        uint16_t idx;
    };

    struct rfile {
        bool open;
        bool with_defaults;
        uint16_t read_size;
        uint16_t start;
        uint16_t count;
        uint32_t file_ofs;
        uint32_t file_size;
        struct cursor *cursors;
#if AP_FILESYSTEM_PARAM_UPLOAD_ENABLED
        ExpandingString *writebuf; // for upload
#endif
#if AP_FILESYSTEM_PARAM_HAVE_STORED
        // Vortex, with stored=1: the names in the parameter storage. The
        // values of the file are the saved values
        AP_Param::StoredIndex *stored;
        uint16_t num_stored; // the count of the parameters of this list. 0: not known
#endif
    } file[max_open_file];

    bool token_seek(const struct rfile &r, const uint32_t data_ofs, struct cursor &c);
    uint8_t pack_param(const struct rfile &r, struct cursor &c, uint8_t *buf);

    // the first and the next parameter of the file. nullptr at the end
    AP_Param *first_param(const struct rfile &r, struct cursor &c, enum ap_var_type &ptype, float &default_val);
    AP_Param *next_param(const struct rfile &r, struct cursor &c, enum ap_var_type &ptype, float &default_val);

#if AP_FILESYSTEM_PARAM_HAVE_STORED
    // the next parameter of the file with stored=1
    AP_Param *next_stored_param(const struct rfile &r, struct cursor &c, enum ap_var_type &ptype, float &default_val) NOINLINE;
#endif

    // the count of all parameters that this file can have
    uint16_t count_params(struct rfile &r);

    // release the memory of an open file
    void free_file(struct rfile &r);

    bool check_file_name(const char *fname);

#if AP_FILESYSTEM_PARAM_UPLOAD_ENABLED
    // finish uploading parameters
    // Vortex: not_saved is true if the parameter storage had no room for a
    // new name
    bool finish_upload(const rfile &r, bool &not_saved);
    static bool upload_is_complete(const uint8_t *b, uint32_t length, uint16_t num_params);
    bool param_upload_parse(const rfile &r, bool &need_retry, bool &not_saved) NOINLINE;
#endif
};

#endif  // AP_FILESYSTEM_PARAM_ENABLED
