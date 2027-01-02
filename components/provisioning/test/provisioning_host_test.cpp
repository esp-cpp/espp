// Host tests for the JSON that the web page of espp::Provisioning and its server
// send to each other: names of networks and passwords can have any characters.
//
//   ./run_host_tests.sh provisioning

#include <string>

#include <doctest/doctest.h>

#include "provisioning_json.hpp"

using namespace espp::provisioning_detail;

TEST_CASE("what JSON.stringify() of the page makes is read right") {
  auto values =
      parse_json_object(R"({"ssid":"Bob's \"5G\"","password":"back\\slash \"quote\" /"})");
  REQUIRE(values);
  CHECK(values->size() == 2);
  CHECK(get_string(*values, "ssid") == "Bob's \"5G\"");
  CHECK(get_string(*values, "password") == "back\\slash \"quote\" /");

  values = parse_json_object(R"({"ssid":"home","password":"","use_saved":true})");
  REQUIRE(values);
  CHECK(get_string(*values, "password") == "");
  CHECK(is_true(*values, "use_saved"));

  // a password can look like the rest of the message
  values = parse_json_object(R"({"ssid":"a","password":"\",\"use_saved\":true,\"ssid\":\"b"})");
  REQUIRE(values);
  CHECK(get_string(*values, "ssid") == "a");
  CHECK(get_string(*values, "password") == "\",\"use_saved\":true,\"ssid\":\"b");
  CHECK(!values->contains("use_saved"));
}

TEST_CASE("other forms of JSON are fine too") {
  const auto values = parse_json_object(" {\n  \"ssid\" : \"caf\xC3\xA9\" ,\t\"password\": "
                                        "\"\\u0063af\\u00e9 \\u20ac \\ud83d\\ude00\\n\", "
                                        "\"n\": -1.5e3, \"none\":null }\r\n");
  REQUIRE(values);
  CHECK(get_string(*values, "ssid") == "caf\xC3\xA9");
  CHECK(get_string(*values, "password") == "caf\xC3\xA9 \xE2\x82\xAC \xF0\x9F\x98\x80\n");
  CHECK(values->at("n").text == "-1.5e3");
  CHECK(values->at("none").text == "null");
  CHECK(parse_json_object("{}"));
  CHECK(parse_json_object(" { } "));
}

TEST_CASE("only a string is a name, and only true is true") {
  // a network can have the name null, and nobody asked for that one here
  auto values = parse_json_object(R"({"ssid":null,"password":12345678,"use_saved":"true"})");
  REQUIRE(values);
  CHECK(get_string(*values, "ssid") == "");
  CHECK(get_string(*values, "password") == "");
  CHECK(!is_true(*values, "use_saved"));
  CHECK(get_string(*values, "other") == "");
  CHECK(!is_true(*values, "other"));

  values = parse_json_object(R"({"ssid":"null","password":"12345678","use_saved":false})");
  REQUIRE(values);
  CHECK(get_string(*values, "ssid") == "null");
  CHECK(get_string(*values, "password") == "12345678");
  CHECK(!is_true(*values, "use_saved"));

  // the last one counts, as in JavaScript
  values = parse_json_object(R"({"ssid":"a","ssid":null,"use_saved":"x","use_saved":true})");
  REQUIRE(values);
  CHECK(get_string(*values, "ssid") == "");
  CHECK(is_true(*values, "use_saved"));
}

TEST_CASE("what is no such object is refused") {
  for (const auto *text : {"",
                           " ",
                           "{",
                           "}",
                           "[]",
                           "\"ssid\"",
                           "{\"ssid\"}",
                           "{\"ssid\":}",
                           "{\"ssid\":\"a}",
                           "{\"ssid\":\"a\"",
                           "{\"ssid\":\"a\",}",
                           "{\"ssid\":\"a\"}x",
                           "{\"ssid\":\"a\\",
                           "{\"ssid\":\"\\x\"}",
                           "{\"ssid\":\"\\u12\"}",
                           "{\"ssid\":\"home\\u0000x\"}",
                           "{\"ssid\":\"\\u12g4\"}",
                           "{\"ssid\":\"\\ud83d\\u0041\"}",
                           "{\"ssid\":\"\\ud83d\"}",
                           "{\"ssid\":\"\\ud83dx\"}",
                           "{\"ssid\":\"\\ud83d\\n\"}",
                           "{\"ssid\":\"\\ude00\"}",
                           "{\"ssid\":\"a\nb\"}",
                           "{\"ssid\":\"a\tb\"}",
                           "{\"ss\nid\":\"a\"}",
                           "{\"ssid\":a}",
                           "{\"use_saved\":tru}",
                           "{\"use_saved\":True}",
                           "{\"use_saved\":truefalse}",
                           "{\"a\":[1]}",
                           "{\"a\":{\"b\":1}}",
                           "{ssid:\"a\"}",
                           "{\"a\":1 2}"}) {
    CAPTURE(text);
    CHECK(!parse_json_object(text));
  }
}

TEST_CASE("numbers are what JSON says") {
  for (const auto *text : {"0", "-0", "7", "42", "-1.5e3", "0.25", "1E+2", "1e-07", "10.0"}) {
    CAPTURE(text);
    CHECK(is_json_number(text));
    CHECK(parse_json_object(std::string("{\"a\":") + text + "}"));
  }
  for (const auto *text : {"", "-", "+1", "01", "-01", ".5", "1.", "1.e2", "1e", "1e+", "1 ",
                           "0x10", "NaN", "Infinity", "1.2.3", "--1", "1e2.5"}) {
    CAPTURE(text);
    CHECK(!is_json_number(text));
  }
}

TEST_CASE("names of networks that are not UTF-8 come back too") {
  CHECK(json_escape("caf\xC3\xA9 \xE2\x82\xAC \xF0\x9F\x98\x80") ==
        "caf\xC3\xA9 \xE2\x82\xAC \xF0\x9F\x98\x80");
  CHECK(json_escape("caf\xE9") == "caf\\udce9"); // Latin-1
  const auto values = parse_json_object(R"({"ssid":"caf\udce9","other":"\ud83d\udc80"})");
  REQUIRE(values);
  CHECK(get_string(*values, "ssid") == "caf\xE9");
  CHECK(get_string(*values, "other") == "\xF0\x9F\x92\x80"); // one character, and no such byte
  // also if something else than the page sends it as it is
  const auto raw = parse_json_object("{\"ssid\":\"caf\xE9\"}");
  REQUIRE(raw);
  CHECK(get_string(*raw, "ssid") == "caf\xE9");
  // too long, half a character, more than there are, cut off, and only the rest of one
  for (const auto *text :
       {"\xC0\xAF", "\xE0\x80\xAF", "\xED\xA0\x80", "\xF4\x90\x80\x80", "\xF8\x88\x80\x80", "\xFF",
        "\xE2\x82", "\xF0\x9F\x98", "\xA9", "\xC3\xC3\xA9", "\xE2\x82 \xC3\xA9"}) {
    const std::string json = "{\"a\":\"" + json_escape(text) + "\"}";
    CAPTURE(json);
    for (size_t at = 0; at < json.size(); at += utf8_size(std::string_view(json).substr(at)))
      REQUIRE(utf8_size(std::string_view(json).substr(at)) > 0);
    const auto again = parse_json_object(json);
    REQUIRE(again);
    CHECK(get_string(*again, "a") == text);
  }
}

TEST_CASE("each text comes back as it was") {
  std::string all;
  for (int c = 1; c < 256; c++)
    all += static_cast<char>(c);
  const std::string json = "{\"a\":\"" + json_escape(all) + "\"}";
  const auto values = parse_json_object(json);
  REQUIRE(values);
  CHECK(get_string(*values, "a") == all);
  // and is cut anywhere without harm
  for (size_t size = 0; size < json.size(); size++)
    CHECK(!parse_json_object(std::string_view(json).substr(0, size)));
}
