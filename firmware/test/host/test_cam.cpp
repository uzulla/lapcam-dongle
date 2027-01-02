#include <initializer_list>
#include <stdio.h>
#include <string.h>
#include <unity.h>

#include "cam_json.h"

using namespace camjson;

// As lapcam's /api/status answers (device/lapcam/system.go), shortened.
static const char kStatus[] =
    "{\"time\":\"2027-01-02T10:00:00+09:00\",\"uptime_s\":943,\"ip\":\"192.168.11.112\",\"hostname\":\"lapcam-f7d5\","
    "\"wifi\":{\"ssid\":\"pit\",\"rssi_dbm\":-41},\"stream\":{\"fps\":10,\"kbps\":1000,\"tx_kbps\":1100},"
    "\"relay\":{\"running\":true,\"autostart\":false,\"ffmpeg_running\":true,\"ffmpeg_elapsed_s\":866,\"restarts\":0,"
    "\"profile\":\"a } \\\"running\\\":false\",\"configured\":true},"
    "\"recording\":{\"active\":false,\"elapsed_s\":0,\"mount\":\"/mnt/mmcblk0p1\",\"sd_mounted\":true,\"free_mb\":100,\"total_mb\":200},"
    "\"image\":{\"hflip\":false,\"vflip\":true},\"ap_mode\":false}";

void setUp() {}
void tearDown() {}

void test_status_sections() {
  const Span relay = section(kStatus, "\"relay\":{");
  TEST_ASSERT_NOT_NULL(relay.begin);
  TEST_ASSERT_EQUAL(1, boolIn(relay, "\"running\":"));
  TEST_ASSERT_EQUAL(0, boolIn(relay, "\"autostart\":"));
  TEST_ASSERT_EQUAL(1, boolIn(relay, "\"ffmpeg_running\":"));
  // after a profile name holding a brace and a look-alike key
  TEST_ASSERT_EQUAL(1, boolIn(relay, "\"configured\":"));
  // the recording's members are not the relay's
  TEST_ASSERT_EQUAL(-1, boolIn(relay, "\"active\":"));
  TEST_ASSERT_EQUAL(-1, boolIn(relay, "\"sd_mounted\":"));

  const Span rec = section(kStatus, "\"recording\":{");
  TEST_ASSERT_EQUAL(0, boolIn(rec, "\"active\":"));
  TEST_ASSERT_EQUAL(1, boolIn(rec, "\"sd_mounted\":"));
  TEST_ASSERT_EQUAL(-1, boolIn(rec, "\"running\":"));
}

void test_missing_and_cut() {
  TEST_ASSERT_NULL(section("{\"error\":\"sign in first\"}", "\"relay\":{").begin);
  TEST_ASSERT_EQUAL(-1, boolIn(section("{}", "\"relay\":{"), "\"running\":"));
  // cut off inside the section: what is there still counts, what is not does not
  const Span cut = section("{\"relay\":{\"running\":true,\"autos", "\"relay\":{");
  TEST_ASSERT_EQUAL(1, boolIn(cut, "\"running\":"));
  TEST_ASSERT_EQUAL(-1, boolIn(cut, "\"autostart\":"));
  // a number where a bool is expected
  TEST_ASSERT_EQUAL(-1, boolIn(whole("{\"active\":1}"), "\"active\":"));
  TEST_ASSERT_EQUAL(1, boolIn(whole("{\"ok\":true,\"op\":\"start\",\"output\":\"\",\"active\":true}"), "\"active\":"));
}

void test_error_text() {
  char out[40];
  TEST_ASSERT_TRUE(errorText("{\"error\":\"record start failed: exit 1 \\\"x\\\"\\nmore\"}", out, sizeof(out)));
  TEST_ASSERT_EQUAL_STRING("record start failed: exit 1 \"x\" more", out);
  TEST_ASSERT_FALSE(errorText("{\"ok\":true}", out, sizeof(out)));
  TEST_ASSERT_FALSE(errorText("{\"error\":\"\"}", out, sizeof(out)));
  char small[8];
  TEST_ASSERT_TRUE(errorText("{\"error\":\"0123456789\"}", small, sizeof(small)));
  TEST_ASSERT_EQUAL_STRING("0123456", small);
}

static int scan(const char* text, size_t piece) {
  AutostartScan s;
  const size_t len = strlen(text);
  for (size_t off = 0; off < len; off += piece) s.feed(text + off, len - off < piece ? len - off : piece);
  return s.value;
}

void test_autostart_scan() {
  // /api/recordings: the files first, the settings after them
  static const char kList[] =
      "{\"files\":[{\"path\":\"2026/11/09/14-42-31.mp4\",\"size\":8000000,\"mtime\":1,\"recording\":false},"
      "{\"path\":\"\\\"settings\\\":{\\\"autostart\\\":false\",\"size\":1,\"mtime\":1,\"recording\":false}],"
      "\"free_mb\":1,\"listed_mb\":7,\"root\":\"/mnt/mmcblk0p1/recordings\","
      "\"settings\":{\"autostart\":true,\"duration_s\":60,\"cleanup_enabled\":false,\"limit_gb\":0,\"min_free_mb\":0},"
      "\"total_mb\":2,\"truncated\":false}";
  for (size_t piece : {size_t{1}, size_t{2}, size_t{7}, size_t{256}, sizeof(kList)}) TEST_ASSERT_EQUAL(1, scan(kList, piece));
  TEST_ASSERT_EQUAL(0, scan("{\"ok\":true,\"settings\":{\"autostart\":false,\"duration_s\":60}}", 5));
  TEST_ASSERT_EQUAL(-1, scan("{\"error\":\"sign in first\"}", 5));
  TEST_ASSERT_EQUAL(-1, scan("{\"settings\":{\"autostart\":", 5));  // cut before the value
  TEST_ASSERT_EQUAL(1, scan("\"\"settings\":{\"autostart\":true", 3));  // a quote right before it
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_status_sections);
  RUN_TEST(test_missing_and_cut);
  RUN_TEST(test_error_text);
  RUN_TEST(test_autostart_scan);
  return UNITY_END();
}
