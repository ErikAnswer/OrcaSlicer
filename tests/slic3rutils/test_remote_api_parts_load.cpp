#include <catch2/catch_test_macros.hpp>

#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "slic3r/GUI/RemoteAPI/LoadNotes.hpp"
#include "slic3r/GUI/RemoteAPI/PartsLoadCheck.hpp"

using namespace Slic3r::GUI::RemoteAPI;
using json  = nlohmann::json;
using Files = std::vector<std::string>;

namespace {

const std::string GEMS  = "C:/models/gems.step";
const std::string GOLD  = "C:/models/gold.stl";
const std::string FLAT  = "C:/models/flat.stl";
const std::string MIXED = "C:/models/mixed.stl";

LoadNotes warned(const std::string &warning)
{
    LoadNotes notes;
    notes.warnings.push_back(warning);
    return notes;
}

json one_object() { return json::array({{{"index", 0}, {"name", "gems"}}}); }

} // namespace

TEST_CASE("Parts loaded from Windows paths with back slashes belong to the files of the request", "[RemoteAPI][PartsLoad]")
{
    CHECK(same_file("C:/models/gold.stl", "C:\\models\\gold.stl"));
    CHECK_FALSE(same_file("C:/models/gold.stl", "C:/models/gold.step"));
    CHECK(files_without_parts({GEMS, GOLD}, {"C:\\models\\gems.step", "C:\\models\\gold.stl"}).empty());
}

TEST_CASE("A file left without parts is refused even when another file's solids make up the count", "[RemoteAPI][PartsLoad]")
{
    const std::string flat_note = zero_volume_note("flat.stl", 1);
    const PartsLoad   load{{GEMS, GOLD, FLAT}, {"C:\\models\\gems.step", "C:\\models\\gems.step", "C:\\models\\gold.stl"}, 1,
                         warned(flat_note)};

    const json refusal = parts_load_refusal(load);

    REQUIRE_FALSE(refusal.is_null());
    CHECK(refusal["error"] == "load_failed");
    CHECK(refusal["files"] == 3);
    CHECK(refusal["parts_read"] == 3);
    CHECK(refusal["files_without_parts"] == json::array({FLAT}));
    CHECK(refusal["errors"] == json::array({flat_note}));
}

TEST_CASE("A file that keeps a part after losing a zero-volume object loads with its warning", "[RemoteAPI][PartsLoad]")
{
    const std::string mixed_note = zero_volume_note("mixed.stl", 1);
    const PartsLoad   load{{MIXED, GOLD}, {"C:\\models\\mixed.stl", "C:\\models\\gold.stl"}, 1, warned(mixed_note)};

    CHECK(parts_load_refusal(load).is_null());

    const json reply = parts_load_reply(one_object(), load.notes);
    CHECK(reply["loaded"] == true);
    CHECK(reply["single_object"] == true);
    CHECK(reply["objects"] == one_object());
    CHECK(reply["warnings"] == json::array({mixed_note}));
}

TEST_CASE("A load that dropped nothing replies without warnings", "[RemoteAPI][PartsLoad]")
{
    const PartsLoad load{{GEMS}, {GEMS, GEMS, GEMS}, 1, {}};

    CHECK(parts_load_refusal(load).is_null());
    CHECK_FALSE(parts_load_reply(one_object(), load.notes).contains("warnings"));
}

TEST_CASE("A file that could not be read refuses the load with its error", "[RemoteAPI][PartsLoad]")
{
    LoadNotes notes;
    notes.errors.push_back(load_error_note("broken.stl", "invalid mesh"));
    const PartsLoad load{{GOLD, "C:/models/broken.stl"}, {GOLD}, 1, notes};

    const json refusal = parts_load_refusal(load);

    CHECK(refusal["files_without_parts"] == json::array({"C:/models/broken.stl"}));
    CHECK(refusal["errors"] == json::array({notes.errors.front()}));
}

TEST_CASE("A load with every file read is still refused when it errs or is not one object", "[RemoteAPI][PartsLoad]")
{
    LoadNotes erred;
    erred.errors.push_back(load_error_note("gold.stl", "units unknown"));
    CHECK(parts_load_refusal({{GOLD, MIXED}, {GOLD, MIXED}, 1, erred})["error"] == "load_failed");

    const json two_objects = parts_load_refusal({{GOLD, MIXED}, {GOLD, MIXED}, 2, {}});
    CHECK(two_objects["error"] == "load_failed");
    CHECK_FALSE(two_objects.contains("files_without_parts"));
}

TEST_CASE("A load that added nothing is refused with only what was noted", "[RemoteAPI][PartsLoad]")
{
    const std::string flat_note = zero_volume_note("flat.stl", 1);

    CHECK(parts_load_refusal({{FLAT, GOLD}, {}, 0, warned(flat_note)}) == json({{"error", "load_failed"}, {"errors", json::array({flat_note})}}));
    CHECK(parts_load_refusal({{FLAT, GOLD}, {}, 0, {}}) == json({{"error", "load_failed"}}));
}
