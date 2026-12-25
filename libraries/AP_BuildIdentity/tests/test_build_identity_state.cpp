/*
  Tests for the state of the image sum in AP_BuildIdentity: while the
  calculation is not finished, no reader gets a sum.

  The object starts in the state PENDING, and only its thread changes the
  state. These tests do not start the thread, so the result does not depend on
  the speed of the computer. The autotest VortexRuleBuildIdentity has the
  finished state, with the sum of the real image.
 */
#include <AP_gtest.h>

#include <string.h>

#include <AP_BuildIdentity/AP_BuildIdentity.h>
#include <AP_Common/ExpandingString.h>
#include <AP_HAL/AP_HAL.h>
#include <AP_Logger/AP_Logger.h>
#include <GCS_MAVLink/GCS_Dummy.h>

const AP_HAL::HAL &hal = AP_HAL::get_HAL();

#if AP_BUILD_IDENTITY_ENABLED && HAL_GCS_ENABLED

GCS_Dummy _gcs;             // the library sends a text
static AP_Logger logger;    // the library writes a log message

TEST(AP_BuildIdentity, PendingGivesNoSum)
{
    const AP_BuildIdentity identity;
    char digest_hex[2*AP_SHA256::DIGEST_LEN+1];
    memset(digest_hex, 'x', sizeof(digest_hex));
    uint32_t size = 1;

    EXPECT_EQ(identity.get_image(digest_hex, size), AP_BuildIdentity::HashState::PENDING);
    EXPECT_STREQ(digest_hex, "");
    EXPECT_EQ(size, 0U);
}

TEST(AP_BuildIdentity, PendingJsonHasNull)
{
    const AP_BuildIdentity identity;
    char buffer[1024] {};
    ExpandingString str(buffer, sizeof(buffer));
    identity.write_json(str);

    ASSERT_FALSE(str.has_failed_allocation());
    const char *json = str.get_string();
    EXPECT_NE(strstr(json, "\"image_hash_state\":\"pending\""), nullptr) << json;
    EXPECT_NE(strstr(json, "\"image_sha256\":null"), nullptr) << json;
    EXPECT_NE(strstr(json, "\"image_size\":null"), nullptr) << json;
    // positive control: the commit is there from the start
    EXPECT_GT(strlen(AP_BuildIdentity::source_sha()), 0U);
    EXPECT_NE(strstr(json, AP_BuildIdentity::source_sha()), nullptr) << json;
}

#if HAL_LOGGING_ENABLED
TEST(AP_BuildIdentity, PendingLogHasNoSum)
{
    const AP_BuildIdentity identity;
    struct log_VBLD pkt;
    memset(&pkt, 'x', sizeof(pkt));
    identity.fill_log(pkt);

    EXPECT_EQ(pkt.hash_state, uint8_t(AP_BuildIdentity::HashState::PENDING));
    EXPECT_EQ(uint32_t(pkt.image_size), 0U);
    EXPECT_EQ(pkt.image_sha256[0], '\0');
    // positive control
    EXPECT_EQ(strncmp(pkt.source_sha, AP_BuildIdentity::source_sha(), sizeof(pkt.source_sha)), 0);
}
#endif

#endif  // AP_BUILD_IDENTITY_ENABLED && HAL_GCS_ENABLED

AP_GTEST_MAIN()
