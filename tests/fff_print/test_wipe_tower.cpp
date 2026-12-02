#include <algorithm>
#include <cmath>
#include <catch2/catch_all.hpp>

#include "libslic3r/Config.hpp"
#include "libslic3r/libslic3r.h"
#include "libslic3r/Point.hpp"
#include "libslic3r/Polygon.hpp"
#include <cstddef>
#include <limits>
#include <map>
#include <set>
#include "libslic3r/Model.hpp"
#include "libslic3r/Print.hpp"
#include <regex>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators_range.hpp>
#include <catch2/catch_message.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/GCode/GCodeProcessor.hpp"
#include "libslic3r/GCodeReader.hpp"
#include "libslic3r/GCode/ToolOrdering.hpp"
#include "libslic3r/GCode/WipeTower.hpp"
#include "libslic3r/GCode/WipeTower2.hpp"
#include "libslic3r/Geometry.hpp"
#include "libslic3r/LocalesUtils.hpp"
#include "libslic3r/ModelArrange.hpp"
#include "libslic3r/PrintConfig.hpp"

#include "test_helpers.hpp"
#include "test_utils.hpp"
#include "libslic3r/PrintBase.hpp"
#include "libslic3r/TriangleMesh.hpp"

using namespace Slic3r;
using namespace Slic3r::Test;

// Taken from the config enum map rather than hand-listed, so a flavor added to GCodeFlavor later
// is covered here without editing this file.
static std::vector<GCodeFlavor> non_klipper_flavors()
{
    std::vector<GCodeFlavor> flavors;
    for (const auto &[name, value] : ConfigOptionEnum<GCodeFlavor>::get_enum_values())
        if (GCodeFlavor(value) != gcfKlipper)
            flavors.push_back(GCodeFlavor(value));
    return flavors;
}

static std::string flavor_name(GCodeFlavor flavor)
{
    return ConfigOptionEnum<GCodeFlavor>::get_enum_names()[int(flavor)];
}

TEST_CASE("Klipper flushes the wipe tower planner queue with M400", "[WipeTower]")
{
    CHECK(std::string(flush_planner_queue_command(gcfKlipper)) == "M400\n");
}

TEST_CASE("Other flavors flush the wipe tower planner queue with a zero dwell", "[WipeTower]")
{
    const GCodeFlavor flavor = GENERATE(from_range(non_klipper_flavors()));
    INFO("gcode flavor: " << flavor_name(flavor));
    CHECK(std::string(flush_planner_queue_command(flavor)) == "G4 S0\n");
}

// 1.5s is exactly representable as a float, so neither form can drift when rounded.
TEST_CASE("Klipper waits in the wipe tower with a millisecond dwell", "[WipeTower]")
{
    CHECK(wait_command(gcfKlipper, 1.5f) == "G4 P1500\n");
}

TEST_CASE("Other flavors wait in the wipe tower with a seconds dwell", "[WipeTower]")
{
    const GCodeFlavor flavor = GENERATE(from_range(non_klipper_flavors()));
    INFO("gcode flavor: " << flavor_name(flavor));
    CHECK(wait_command(flavor, 1.5f) == "G4 S1.500\n");
}

// The prime tower is validated against the real printable outline, so the placement clamps have to
// agree with it wherever that outline is not a rectangle. A regular hexagon inscribed in a 200mm
// circle stands in for the shipped delta beds.
TEST_CASE("The wipe tower placement clamp follows a non-rectangular bed outline", "[WipeTower]")
{
    const coord_t margin = scaled<coord_t>(1.);
    auto square_at = [](double x, double y, double side) {
        return BoundingBox(Point::new_scale(x, y), Point::new_scale(x + side, y + side));
    };
    // Does the footprint, padded by pad, sit inside the outline once the returned move is applied?
    auto lands_inside = [](BoundingBox box, const Polygons &bed, const Vec2f &move, coord_t pad) {
        box.translate(Point::new_scale(move.x(), move.y()));
        return diff(Polygons{box.inflated(pad).polygon()}, bed).empty();
    };

    const Polygons hex_bed{make_circle_num_segments(scaled<double>(100.), 6)};
    const Polygons square_bed{Polygon::new_scale(Pointfs{{0., 0.}, {200., 0.}, {200., 200.}, {0., 200.}})};

    SECTION("a rectangular bed is left to the bounding box clamp") {
        const Vec2f move = WipeTower::move_box_inside_polygon(square_at(50., 50., 30.), square_bed, margin);
        CHECK_THAT(move.x(), Catch::Matchers::WithinAbs(0., 1e-6));
        CHECK_THAT(move.y(), Catch::Matchers::WithinAbs(0., 1e-6));
    }

    // Dragging the tower off one edge may not pull it away from the other, or it would jump out from
    // under the cursor instead of sliding along the edge.
    SECTION("only the violated axis is clamped") {
        const Vec2f move = WipeTower::move_box_inside_polygon(square_at(185., 50., 30.), square_bed, margin);
        CHECK_THAT(move.x(), Catch::Matchers::WithinAbs(-16., 1e-6));
        CHECK_THAT(move.y(), Catch::Matchers::WithinAbs(0., 1e-6));
    }

    SECTION("a footprint already inside the outline is left alone") {
        const Vec2f move = WipeTower::move_box_inside_polygon(square_at(-15., -15., 30.), hex_bed, margin);
        CHECK_THAT(move.x(), Catch::Matchers::WithinAbs(0., 1e-6));
        CHECK_THAT(move.y(), Catch::Matchers::WithinAbs(0., 1e-6));
    }

    SECTION("a footprint in the bounding box corner is pulled onto the bed") {
        const BoundingBox box = square_at(55., 50., 30.);
        REQUIRE_FALSE(lands_inside(box, hex_bed, Vec2f::Zero(), margin)); // in the bbox, off the hexagon
        CHECK(lands_inside(box, hex_bed, WipeTower::move_box_inside_polygon(box, hex_bed, margin), margin));
    }

    // An unresolved auto brim width reaches the drag clamp as a negative margin. Padding by it would
    // shrink the footprint and hand back a position the slice validation still rejects.
    SECTION("a negative margin still lands the footprint inside the outline") {
        const BoundingBox box = square_at(55., 50., 30.);
        const coord_t     brim = scaled<coord_t>(-0.5);
        CHECK(lands_inside(box, hex_bed, WipeTower::move_box_inside_polygon(box, hex_bed, brim), 0));
    }

    SECTION("a footprint too large for the bed is left alone") {
        const Vec2f move = WipeTower::move_box_inside_polygon(square_at(-200., -200., 400.), hex_bed, margin);
        CHECK_THAT(move.x(), Catch::Matchers::WithinAbs(0., 1e-6));
        CHECK_THAT(move.y(), Catch::Matchers::WithinAbs(0., 1e-6));
    }
}

// The cases above only exercise the helpers in isolation. The one below slices a real
// two-filament print, so it also covers the binding constraint of both changes: that the
// configured `gcode_flavor` reaches the wipe tower writer and lands in the exported G-code.

// The G-code inside each WIPE_TOWER_START/WIPE_TOWER_END pair, concatenated, so an M400 emitted
// outside the tower (e.g. GCodeProcessor's pre-heat injector) cannot create a false match.
static std::string wipe_tower_regions(const std::string &gcode)
{
    const std::string &start_tag = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_Start);
    const std::string &end_tag   = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_End);
    std::string regions;
    size_t pos = 0;
    while (true) {
        size_t start = gcode.find(start_tag, pos);
        if (start == std::string::npos)
            break;
        size_t end = gcode.find(end_tag, start);
        if (end == std::string::npos)
            break;
        regions.append(gcode, start, end - start);
        pos = end + 1;
    }
    return regions;
}

// A per-layer toolchange between the wall and infill filaments, same shape as
// test_multifilament.cpp's "Each feature prints with its assigned filament", so the wipe tower
// runs its toolchange path (and so `flush_planner_queue()`) on every layer.
static DynamicPrintConfig wipe_tower_toolchange_config(const std::string &gcode_flavor)
{
    return multifilament_config(2, {
        { "sparse_infill_filament_id",  1 },
        { "internal_solid_filament_id", 1 },
        { "top_surface_filament_id",    1 },
        { "bottom_surface_filament_id", 1 },
        { "outer_wall_filament_id",     2 },
        { "inner_wall_filament_id",     2 },
        { "enable_prime_tower",         true },
        { "wipe_tower_x",               50 }, // inside the 200x200 test bed
        { "wipe_tower_y",               50 }, // (the default y, 220, is not)
        { "layer_height",               0.3 },
        { "gcode_flavor",               gcode_flavor },
    });
}

// Slices a 10mm cube under `config`. Not plain Test::slice: a brand-new Print's first `apply()`
// counts one filament in use, and DynamicPrintConfig::normalize_fdm_2's single-filament rule then
// clears `enable_prime_tower`. A second apply, once init_print's regions have settled, sees both
// filaments and the tower survives.
static std::string slice_with_prime_tower(const DynamicPrintConfig &config)
{
    Print print;
    Model model;
    init_print({ cube(10) }, print, model, config);
    print.apply(model, config);
    return gcode(print);
}

// change_filament_gcode for the Klipper sections: a marker comment, so no slicer output changes.
static const char *const toolchange_mark = "; TOOLCHANGE_MARK\n";

// On Klipper the tower syncs motion only right before a temperature command and, with
// `sync_before_change`, once per toolchange at the end of the unload, so change_filament_gcode
// can't run while the unload is still queued. Any other M400 just stalls the toolhead.
static bool m400_only_where_needed(const std::string &gcode, bool sync_before_change)
{
    bool synced = false; // a bare M400 since the last change_filament_gcode
    std::istringstream lines(gcode);
    for (std::string line, prev; std::getline(lines, line); prev = line) {
        if (prev == "M400" && line.rfind("M104", 0) != 0 && line.rfind("M109", 0) != 0) {
            if (!sync_before_change || synced)
                return false;
            synced = true;
        }
        if (line.find("; TOOLCHANGE_MARK") != std::string::npos) {
            if (sync_before_change && !synced)
                return false;
            synced = false;
        }
    }
    return true;
}

// The cooldown back to the base temperature after an interface wipe closes the toolchange, so a
// wipe tower region ends right after it. Returns how many there are, or 0 if any of them is synced.
static size_t unsynced_interface_cooldowns(const std::string &tower)
{
    const std::string next_region = ";" + GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_Start);
    size_t cooldowns = 0;
    for (size_t pos = tower.find("\nM104 "); pos != std::string::npos; pos = tower.find("\nM104 ", pos + 1)) {
        const size_t eol = tower.find('\n', pos + 1);
        if (eol == std::string::npos
            || (tower.compare(eol + 1, std::string::npos, ";") != 0 && tower.compare(eol + 1, next_region.size(), next_region) != 0))
            continue; // not the last line of its region
        if (pos >= 4 && tower.compare(pos - 4, 4, "M400") == 0)
            return 0;
        ++cooldowns;
    }
    return cooldowns;
}

// The wipe tower regions of a slice under `config`. Post-processed tower moves start with "G1  "
// (two spaces); a bare "G1 Y" is a move glued to a placeholder line, which skipped
// post_process_wipe_tower_moves and kept tower-local coordinates.
static std::string sliced_wipe_tower(const DynamicPrintConfig &config)
{
    const std::string tower = wipe_tower_regions(slice_with_prime_tower(config));
    REQUIRE_FALSE(tower.empty());
    CHECK_THAT(tower, !Catch::Matchers::ContainsSubstring("\nG1 Y"));
    return tower;
}

TEST_CASE("The wipe tower's toolchange planner flush follows the gcode flavor", "[WipeTower]")
{
    SECTION("klipper") {
        const std::string tower_type = GENERATE("type1", "type2");
        CAPTURE(tower_type);
        DynamicPrintConfig config = wipe_tower_toolchange_config("klipper");
        config.set_deserialize_strict({ { "wipe_tower_type", tower_type }, { "change_filament_gcode", toolchange_mark } });
        const std::string tower = sliced_wipe_tower(config);
        CHECK_THAT(tower, !Catch::Matchers::ContainsSubstring("G4 S0"));
        // Only type2 syncs at the end of the unload; type1's toolchange_Unload is compiled out.
        CHECK(m400_only_where_needed(tower, tower_type == std::string("type2")));
    }
    SECTION("marlin") {
        const std::string tower = sliced_wipe_tower(wipe_tower_toolchange_config("marlin"));
        CHECK_THAT(tower, Catch::Matchers::ContainsSubstring("G4 S0"));
        CHECK_THAT(tower, !Catch::Matchers::ContainsSubstring("M400"));
    }
    SECTION("klipper, single extruder multi material") {
        // The SEMM path changes the temperature inside the tower; the sync before M104 must stay.
        DynamicPrintConfig config = wipe_tower_toolchange_config("klipper");
        config.set_deserialize_strict({ { "single_extruder_multi_material", "1" }, { "change_filament_gcode", toolchange_mark } });
        const std::string tower = sliced_wipe_tower(config);
        CHECK_THAT(tower, Catch::Matchers::ContainsSubstring("M400\nM104"));
        CHECK(m400_only_where_needed(tower, true));
    }
    SECTION("klipper, tower interface features") {
        // The interface M109 is stripped from the tower by GCode.cpp; its sync line must go with it.
        // The cooldown back to the base temperature after the wipe isn't synced either; other M104s
        // (the single extruder multi material path of this config) still are.
        DynamicPrintConfig config = wipe_tower_toolchange_config("klipper");
        config.set_deserialize_strict({ { "enable_tower_interface_features", "1" },
                                        { "nozzle_temperature_range_high", "250,250" },
                                        { "change_filament_gcode", toolchange_mark } });
        const std::string tower = sliced_wipe_tower(config);
        CHECK(m400_only_where_needed(tower, true));
        CHECK(unsynced_interface_cooldowns(tower) > 0);
    }
}

TEST_CASE("The wipe tower sets Klipper's acceleration and accel_to_decel on one line", "[WipeTower]")
{
    // On separate lines, current Klipper finds nothing it reads on the ACCEL_TO_DECEL one and 0.13
    // derives the cruise ratio from the acceleration before the change.
    DynamicPrintConfig config = wipe_tower_toolchange_config("klipper");
    // Type 2 towers leave the acceleration to the main G-code writer.
    config.set_deserialize_strict({ { "wipe_tower_type", "type1" },
                                    { "accel_to_decel_enable", "1" }, { "accel_to_decel_factor", "50%" },
                                    { "default_acceleration", "1000" }, { "travel_acceleration", "2000" },
                                    { "machine_max_acceleration_extruding", "5000" } });
    const std::string tower = wipe_tower_regions(slice_with_prime_tower(config));
    REQUIRE_THAT(tower, Catch::Matchers::ContainsSubstring("SET_VELOCITY_LIMIT ACCEL="));
    CHECK_THAT(tower, Catch::Matchers::ContainsSubstring(" MINIMUM_CRUISE_RATIO=0.5\n"));
    CHECK_THAT(tower, !Catch::Matchers::ContainsSubstring("SET_VELOCITY_LIMIT ACCEL_TO_DECEL") &&
                      !Catch::Matchers::ContainsSubstring("M204"));
}

TEST_CASE("The wipe tower's G-code moves keep a decimal point in a comma-decimal locale", "[WipeTower]")
{
    // The GUI slices on a thread that keeps the user's numeric locale.
    CommaNumericLocale comma;
    CNumericLocalesSetter restore;
    if (! comma.apply())
        SKIP("no locale with a comma decimal separator is installed");
    DynamicPrintConfig config = wipe_tower_toolchange_config("klipper");
    // Type 1 towers join their toolchange blocks with a travel move of their own.
    config.set_deserialize_strict({ { "wipe_tower_type", "type1" } });
    const std::string gcode = slice_with_prime_tower(config);
    REQUIRE_FALSE(wipe_tower_regions(gcode).empty());
    std::istringstream lines(gcode);
    for (std::string line; std::getline(lines, line);)
        if (! line.empty() && line.front() == 'G' && line.find(',') != std::string::npos)
            FAIL_CHECK(line);
}

TEST_CASE("The wipe tower's flow tags keep a decimal point in a comma-decimal locale", "[WipeTower]")
{
    // GCodeProcessor parses these values with the C locale: a comma makes it log an error and
    // ignore the tag, leaving the extrusion width and height it assumes to its own defaults.
    CommaNumericLocale comma;
    CNumericLocalesSetter restore;
    if (! comma.apply())
        SKIP("no locale with a comma decimal separator is installed");
    DynamicPrintConfig config = wipe_tower_toolchange_config("klipper");
    config.set_deserialize_strict({ { "wipe_tower_type", "type1" } });
    const std::string gcode = slice_with_prime_tower(config);
    // WipeTowerWriter forces the BBL flag, so the tower writes these spellings on every printer.
    // By the time the test asks, export has reset the flag for this Klipper config and
    // reserved_tag() would hand back the main G-code's ";HEIGHT:" / ";WIDTH:" instead.
    // The width and height tags are both written by the writer's constructor, before the
    // tower's start tag, so scan the whole slice.
    const std::string height_tag = "; LAYER_HEIGHT: ";
    const std::string width_tag  = "; LINE_WIDTH: ";
    size_t heights = 0;
    size_t widths  = 0;
    std::istringstream lines(gcode);
    for (std::string line; std::getline(lines, line);) {
        const bool is_height = line.compare(0, height_tag.size(), height_tag) == 0;
        const bool is_width  = line.compare(0, width_tag.size(), width_tag) == 0;
        if (! is_height && ! is_width)
            continue;
        if (is_height)
            ++heights;
        else
            ++widths;
        if (line.find(',') != std::string::npos)
            FAIL_CHECK(line);
    }
    CHECK(heights > 0);
    CHECK(widths > 0);
}

// What Print feeds the shared estimate. The libslic3r WipeTowerEstimate cases cannot see this:
// they call the estimator directly. The estimate counts the filaments the print really uses,
// so the two-filament shape gives the outer wall the second one.
static DynamicPrintConfig tower_estimate_config(const char *wall_type, unsigned int filaments = 2)
{
    // 100 mm3 per purge on a 50 mm wide tower: one purge is 100/(layer_height * 50) of depth.
    return multifilament_config(filaments, {
        { "outer_wall_filament_id",         filaments == 2 ? "2" : "1" },
        { "enable_prime_tower",             "1"       },
        { "wipe_tower_wall_type",           wall_type },
        { "prime_tower_width",              "50"      },
        { "prime_volume",                   "100"     },
        { "prime_tower_infill_gap",         "100%"    },
        { "prime_tower_brim_width",         "3"       },
        { "purge_in_prime_tower",           "0"       },
        { "single_extruder_multi_material", "0"       },
        { "timelapse_type",                 "0"       },
        { "layer_height",                   "0.2"     },
        { "enable_wrapping_detection",      "0"       },
        { "raft_layers",                    "0"       } });
}

// The filament a Type 1 tower extrudes for two 20 mm cubes on filaments 1 and 2, so every layer changes
// filament, given the process prime volume and the prime volume of each filament.
static double type1_tower_filament(const char *prime_volume, const char *filament_prime_volume)
{
    DynamicPrintConfig config = tower_estimate_config("rectangle");
    config.set_deserialize_strict({ { "wipe_tower_type",       "type1" },
                                    { "prime_volume",          prime_volume },
                                    { "filament_prime_volume", filament_prime_volume },
                                    { "wipe_tower_x",          "120" },
                                    { "wipe_tower_y",          "120" } });
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides = { {}, { { "extruder", "2" } } };
    Print print;
    Model model;
    init_print({ cube(20), cube(20) }, print, model, config, &overrides);
    const std::string gcode = Slic3r::Test::gcode(print);

    // The filament extruded under the prime tower's role tag.
    double      extruded = 0.;
    bool        in_tower = false;
    GCodeReader parser;
    parser.apply_config(print.config());
    parser.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw.rfind(";TYPE:", 0) == 0 || raw.rfind("; FEATURE: ", 0) == 0)
            in_tower = raw.find("Prime tower") != std::string_view::npos;
        else if (in_tower && line.extruding(self))
            extruded += line.dist_E(self);
    });
    return extruded;
}

TEST_CASE("The Type 1 tower purges the prime volume of each filament, not the process one", "[WipeTower]")
{
    const double filament_45 = type1_tower_filament("45", "45,45");
    REQUIRE(filament_45 > 0.);
    CHECK_THAT(type1_tower_filament("5", "45,45"), Catch::Matchers::WithinRel(filament_45, 1e-6));
    CHECK_THAT(type1_tower_filament("60", "45,45"), Catch::Matchers::WithinRel(filament_45, 1e-6));
    CHECK(type1_tower_filament("45", "15,15") < filament_45);
}

TEST_CASE("The tower is sized for the thinnest layer any object on the plate is sliced at", "[WipeTower]")
{
    // The tower has to survive its thinnest layer, so an override finer than the preset drives
    // the estimate even on the second object. Two 20 mm cubes, the second at 0.1 mm.
    const DynamicPrintConfig config = tower_estimate_config("rectangle");
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides = {
        {}, { { "layer_height", "0.1" } } };

    Print print;
    Model model;
    init_print({ cube(20), cube(20) }, print, model, config, &overrides);

    // One purge at 0.1 mm: 100 / (0.1 * 50) = 20 mm, above the 20 mm-tall tower's stability
    // floor. At the preset's 0.2 mm it would be half that, so the two are easy to tell apart.
    const float floor_20mm = WipeTower::get_limit_depth_by_height(20.f);
    REQUIRE(floor_20mm < 10.f);
    CHECK_THAT(print.wipe_tower_data(2).depth, Catch::Matchers::WithinAbs(20., 1e-4));
}

TEST_CASE("Validation is given the tower's effective width, not the configured one", "[WipeTower]")
{
    // A rib wall squares the tower, so its width is its depth. Validation reads this rather
    // than re-deriving the rule from the wall type.
    Print print;
    Model model;

    SECTION("a rectangle wall keeps the configured width") {
        const DynamicPrintConfig config = tower_estimate_config("rectangle");
        init_print({ cube(20) }, print, model, config);
        const WipeTowerData &data = print.wipe_tower_data(2);
        CHECK_THAT(data.width, Catch::Matchers::WithinAbs(50., 1e-4));
        CHECK(data.depth < data.width);
    }

    SECTION("a rib wall reports the squared footprint") {
        const DynamicPrintConfig config = tower_estimate_config("rib");
        init_print({ cube(20) }, print, model, config);
        const WipeTowerData &data = print.wipe_tower_data(2);
        CHECK_THAT(data.width, Catch::Matchers::WithinAbs(data.depth, 1e-4));
        CHECK(data.width > 0.f);
    }
}

TEST_CASE("Generating the tower keeps its reported width current", "[WipeTower]")
{
    // width is handed out after the slice, so leaving it at the estimate reports a zero-width
    // tower to every post-generation consumer.
    const DynamicPrintConfig config = wipe_tower_toolchange_config("marlin");
    Print print;
    Model model;
    init_print({ cube(10) }, print, model, config);
    print.apply(model, config);
    REQUIRE(print.wipe_tower_data(2).width > 0.f);

    print.process();
    REQUIRE(print.is_step_done(psWipeTower));
    const WipeTowerData &data = print.wipe_tower_data();
    // A width the generator never wrote reads as zero. A rib wall squares the tower, so the
    // generated width is the body square: under the configured 50 mm, and inside the depth.
    CHECK(data.width > 0.f);
    CHECK(data.width < 50.f);
    CHECK(data.width <= data.depth + EPSILON);
}

TEST_CASE("A single-filament plate reserves a tower only when one is actually printed", "[WipeTower]")
{
    // The estimate has to answer this the way Print::apply does: reporting no tower for one
    // that is built collapses the validation hull to a point, and reporting one for a tower
    // that is not built takes that bed area away from the arranger and draws a preview box
    // over nothing.
    Print print;
    Model model;

    SECTION("no tool change and nothing else that prints one") {
        const DynamicPrintConfig config = tower_estimate_config("rib", 1);
        init_print({ cube(20) }, print, model, config);
        REQUIRE_FALSE(print.has_wipe_tower());
        CHECK_THAT(print.wipe_tower_data(1).depth, Catch::Matchers::WithinAbs(0., 1e-6));
    }

    // A raft puts the tower on every layer below the object, but only where there is a tower:
    // Print::apply runs normalize_fdm_2, which clears enable_prime_tower for a plate that
    // purges one filament and has neither smooth timelapse nor wrapping detection on.
    SECTION("a raft alone does not print one") {
        DynamicPrintConfig config = tower_estimate_config("rib", 1);
        config.set_deserialize_strict({ { "raft_layers", "3" } });
        init_print({ cube(20) }, print, model, config);
        REQUIRE_FALSE(print.config().enable_prime_tower.value);
        REQUIRE_FALSE(print.has_wipe_tower());
        CHECK_THAT(print.wipe_tower_data(1).depth, Catch::Matchers::WithinAbs(0., 1e-6));
    }

    SECTION("smooth timelapse prints one, and keeps enable_prime_tower on") {
        DynamicPrintConfig config = tower_estimate_config("rib", 1);
        config.set_deserialize_strict({ { "timelapse_type", "1" } });
        init_print({ cube(20) }, print, model, config);
        REQUIRE(print.has_wipe_tower());
        CHECK(print.wipe_tower_data(1).depth > 0.f);
    }
}

// Filament 2 on the top surface only, so every layer below it is a toolchange-free tower layer: the
// run "Combine sparse layers" folds. The two heights decide whether anything folds, so they are the
// caller's business.
static DynamicPrintConfig sparse_run_config(double layer_height, const char *max_layer_height, bool combine)
{
    DynamicPrintConfig config = multifilament_config(2, {
        { "top_surface_filament_id",        2     },
        { "enable_prime_tower",             true  },
        { "wipe_tower_x",                   50    }, // inside the 200x200 test bed
        { "wipe_tower_y",                   50    },
        { "prime_tower_width",              35    },
        { "min_layer_height",               "0.08"},
        { "single_extruder_multi_material", true  },
        { "timelapse_type",                 "0"   },
        { "enable_wrapping_detection",      false },
        { "raft_layers",                    "0"   } });
    // A taller first layer would top the plan and hide what the run does, so slice at one height.
    config.set_deserialize_strict({ { "layer_height",               std::to_string(layer_height) },
                                    { "initial_layer_print_height", std::to_string(layer_height) },
                                    { "max_layer_height", max_layer_height },
                                    { "wipe_tower_sparse_layers_combination", combine ? "1" : "0" } });
    return config;
}

// What a sliced tower did with its sparse run.
struct SparseRunResult { size_t planned, sparse, folded; float tallest_printed, printed_height; std::string gcode; };

static SparseRunResult slice_sparse_run(const DynamicPrintConfig &config)
{
    Print print;
    Model model;
    init_print({ cube(10) }, print, model, config);
    print.apply(model, config);
    print.process();
    REQUIRE(print.is_step_done(psWipeTower));

    SparseRunResult r{};
    for (const std::vector<WipeTower::ToolChangeResult> &layer : print.wipe_tower_data().tool_changes) {
        if (layer.empty())
            continue;
        ++r.planned;
        if (wipe_tower_layer_is_sparse(layer))
            ++r.sparse;
        if (wipe_tower_layer_is_combined_away(layer)) {
            ++r.folded;
        } else {
            r.tallest_printed = std::max(r.tallest_printed, layer.front().layer_height);
            r.printed_height += layer.front().layer_height;
        }
    }
    r.gcode = Slic3r::Test::gcode(print);
    return r;
}

// How often the G-code declares `height` in the tag this printer's processor reads. The dialect is a
// global the exporter sets from the printer, so this is only correct after a slice - the point below.
static size_t count_height_tags(const std::string &gcode, const char *height)
{
    const std::string tag = ";" + GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Height) + height + "\n";
    size_t n = 0;
    for (size_t p = gcode.find(tag); p != std::string::npos; p = gcode.find(tag, p + 1))
        ++n;
    return n;
}

TEST_CASE("Combining sparse layers folds a run into whole layers the nozzle can lay down", "[WipeTower]")
{
    // 0.1 mm layers under a 0.32 mm cap: three fit (0.3), a fourth does not, so a run prints once
    // every three layers at 0.3 mm.
    const SparseRunResult plain    = slice_sparse_run(sparse_run_config(0.1, "0.32", false));
    const SparseRunResult combined = slice_sparse_run(sparse_run_config(0.1, "0.32", true));

    REQUIRE(plain.planned == combined.planned); // the plan still has one layer per object layer
    REQUIRE(plain.sparse > 10);
    CHECK(plain.folded == 0);
    CHECK_THAT(plain.tallest_printed, Catch::Matchers::WithinAbs(0.1f, 1e-4f));

    CHECK(combined.folded > 0);
    CHECK_THAT(combined.tallest_printed, Catch::Matchers::WithinAbs(0.3f, 1e-4f));
    // Two of every three sparse layers fold away, leaving the toolchange layers untouched.
    CHECK(combined.folded <= plain.sparse);
    CHECK(combined.folded >= plain.sparse / 2);
    // What folds away comes back as height on the layer that prints the run: no gap, nothing twice.
    CHECK_THAT(combined.printed_height, Catch::Matchers::WithinAbs(plain.printed_height, 1e-3f));
}

TEST_CASE("A run too thin to reach the nozzle's layer height is left alone", "[WipeTower]")
{
    // Only whole layers merge, so two 0.2 mm layers (0.4) do not fit a 0.32 mm maximum and the tower
    // prints as if the option were off. This is the common 0.4 nozzle case; the tooltip says so.
    const SparseRunResult plain    = slice_sparse_run(sparse_run_config(0.2, "0.32", false));
    const SparseRunResult combined = slice_sparse_run(sparse_run_config(0.2, "0.32", true));

    REQUIRE(plain.sparse > 10);
    CHECK(combined.folded == 0);
    CHECK(combined.planned == plain.planned);
    CHECK_THAT(combined.tallest_printed, Catch::Matchers::WithinAbs(0.2f, 1e-4f));
}

TEST_CASE("A merged tower layer declares its own height to the G-code processor", "[WipeTower]")
{
    // Each writer declares a height in a hardcoded tag dialect while the processor reads only its
    // printer's, so one of them is always dropped. A merged layer is the first time that shows, as a
    // thick layer drawn and costed as a thin one. 0.2 mm layers under a 0.42 mm maximum merge in pairs.
    const SparseRunResult plain    = slice_sparse_run(sparse_run_config(0.2, "0.42", false));
    const SparseRunResult combined = slice_sparse_run(sparse_run_config(0.2, "0.42", true));

    REQUIRE(combined.folded > 0);
    CHECK_THAT(combined.tallest_printed, Catch::Matchers::WithinAbs(0.4f, 1e-4f));
    // Every layer that prints a merged run has to say so, and nothing may say so without the option.
    CHECK(count_height_tags(combined.gcode, "0.4") - count_height_tags(plain.gcode, "0.4") == combined.folded);
}

// Filament 2 only for the bottom 2mm of a 10mm cube, nothing changes for the remaining ~8mm, so the
// wipe tower's last active layer sits well below the object's last printed layer.
static std::string slice_short_tower_cube(Print &print, const DynamicPrintConfig &config)
{
    Model model;
    auto *obj = model.add_object();
    obj->add_volume(cube(10));
    obj->add_instance();
    DynamicPrintConfig range_config;
    range_config.set_key_value("extruder", new ConfigOptionInt(2));
    range_config.set_key_value("layer_height", new ConfigOptionFloat(0.3));
    obj->layer_config_ranges[{0.0, 2.0}].assign_config(std::move(range_config));

    arrange_objects(model, InfiniteBed{}, ArrangeParams{ scaled(min_object_distance(config)) });
    for (auto *mo : model.objects) {
        mo->ensure_on_bed();
        print.auto_assign_extruders(mo);
    }
    print.apply(model, config);
    print.apply(model, config); // second apply, same reason as slice_with_prime_tower
    print.validate();
    print.set_status_silent();
    print.process();
    return Slic3r::Test::gcode(print);
}

static DynamicPrintConfig short_tower_config(bool ramming)
{
    return multifilament_config(2, {
        { "enable_prime_tower",             true },
        { "wipe_tower_x",                   50 },
        { "wipe_tower_y",                   50 },
        { "layer_height",                   0.3 },
        { "gcode_flavor",                   "marlin" },
        { "single_extruder_multi_material", ramming ? "1" : "0" },
        { "enable_filament_ramming",        ramming ? "1" : "0" },
        { "purge_in_prime_tower",           "1" },
    });
}

// A SEMM/MMU print with ramming must still ram+unload the last filament at print end even when
// the tower's last real toolchange isn't on the object's very last layer (the common case).
TEST_CASE("The final unload ramming still prints when the wipe tower stops growing before the last layer", "[WipeTower]")
{
    Print print;
    const std::string g = slice_short_tower_cube(print, short_tower_config(true));
    REQUIRE(print.wipe_tower_data(2).tool_ordering.back().wipe_tower_partitions == 0);

    // One ramming block for the mid-print toolchange, one more for the final end-of-print unload.
    const size_t first_ramming = g.find("Ramming start");
    REQUIRE(first_ramming != std::string::npos);
    const size_t final_ramming = g.find("Ramming start", first_ramming + 1);
    REQUIRE(final_ramming != std::string::npos);
    CHECK(g.find("Ramming start", final_ramming + 1) == std::string::npos);

    // The final unload comes after every per-layer "current Z" comment, i.e. after the object has
    // finished printing, not interleaved with it.
    const size_t last_layer_z_comment = g.rfind(";Z:");
    REQUIRE(last_layer_z_comment != std::string::npos);
    CHECK(last_layer_z_comment < final_ramming);

    // The unload is done at the object's top layer over the tower: the head must not descend
    // below it on the way there, which would cut through the part.
    const double top_z = std::stod(g.substr(last_layer_z_comment + 3));
    // The ";Z:" comment precedes the move up to that layer, so only measure once the head is there.
    double min_z_since_top_layer = std::numeric_limits<double>::max();
    bool   at_top_layer          = false;
    GCodeReader reader;
    reader.parse_buffer(g, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        if (line.raw().rfind(";Z:", 0) == 0) {
            at_top_layer          = false;
            min_z_since_top_layer = std::numeric_limits<double>::max();
        } else {
            at_top_layer = at_top_layer || self.z() >= top_z - EPSILON;
            if (at_top_layer)
                min_z_since_top_layer = std::min(min_z_since_top_layer, double(self.z()));
        }
    });
    REQUIRE(at_top_layer);
    CHECK(min_z_since_top_layer >= top_z - EPSILON);
}

// Without ramming nothing needs the final unload, and it would only add a move down to a tower
// that stopped below the top of the object.
TEST_CASE("No final unload is generated when the tower stops short and nothing rams", "[WipeTower]")
{
    Print print;
    slice_short_tower_cube(print, short_tower_config(false));
    REQUIRE(print.wipe_tower_data(2).tool_ordering.back().wipe_tower_partitions == 0);
    REQUIRE(print.wipe_tower_data(2).final_purge);
    CHECK(print.wipe_tower_data(2).final_purge->gcode.empty());
}

// Without SEMM the final purge only rams, with no retraction or parking, so on a short tower it would just
// print ramming lines in mid-air.
TEST_CASE("No final unload is generated for a short tower when a toolchanger's last filament rams", "[WipeTower]")
{
    DynamicPrintConfig config = short_tower_config(false);
    config.set_deserialize_strict({ { "filament_multitool_ramming", "1,1" } });
    Print print;
    slice_short_tower_cube(print, config);
    REQUIRE(print.wipe_tower_data(2).tool_ordering.back().wipe_tower_partitions == 0);
    REQUIRE(print.wipe_tower_data(2).final_purge);
    CHECK(print.wipe_tower_data(2).final_purge->gcode.empty());
}

TEST_CASE("A tower printed without a tool change is still validated against the bed", "[WipeTower]")
{
    // Wrapping detection prints a tower on a plate that purges one filament. Neither the old
    // estimate (which read the wall type and smooth timelapse) nor the old containment gate (the
    // filament count or smooth timelapse) knew about it, so between them that tower was never
    // checked against the bed.
    Print print;
    Model model;
    DynamicPrintConfig config = tower_estimate_config("rectangle", 1);
    // Relative E without a per-layer G92 is rejected before the tower is ever looked at, and
    // has_wipe_tower() wants a real exclusion polygon before it honours wrapping detection.
    config.set_deserialize_strict({ { "enable_wrapping_detection", "1" },
                                    { "wrapping_exclude_area", "180x180,190x180,190x190,180x190" },
                                    { "wipe_tower_x", "500" }, { "wipe_tower_y", "500" },                                    { "use_relative_e_distances", "0" } });

    init_print({ cube(20) }, print, model, config);
    REQUIRE(print.extruders(true).size() == 1);
    REQUIRE(print.has_wipe_tower());
    CHECK(print.wipe_tower_data(1).depth > 0.f);
    CHECK_THAT(print.validate().string, Catch::Matchers::ContainsSubstring("printable area"));
}

// Two nozzles over a 200 mm bed, nozzle 1 reaching x up to `left_max` and nozzle 2 x from `right_min`,
// with a 20 mm cube at the bed's left and, when `filaments` is 2, a prime tower at (30, 150).
static StringObjectException validate_on_two_nozzle_areas(double left_max, double right_min, unsigned int filaments)
{
    DynamicPrintConfig config = tower_estimate_config("rectangle", filaments);
    config.set_num_extruders(2);
    config.set_deserialize_strict({
        { "nozzle_diameter",           "0.4,0.4" },
        { "printer_extruder_id",       "1,2" },
        { "printer_extruder_variant",  "Direct Drive Standard,Direct Drive Standard" },
        { "printable_area",            "0x0,200x0,200x200,0x200" },
        { "extruder_printable_height", "0,0" },
        { "filament_map_mode",         "Manual" },
        { "filament_map",              filaments == 2 ? "1,2" : "1" },
        { "wipe_tower_x",              "30" },
        { "wipe_tower_y",              "150" },
        { "layer_change_gcode",        "G92 E0\n" } }); // validate() relative-E reset
    size_flush_to_nozzles(config);
    config.set_key_value("extruder_printable_area", new ConfigOptionPointsGroups{
        { { 0., 0. }, { left_max, 0. }, { left_max, 200. }, { 0., 200. } },
        { { right_min, 0. }, { 200., 0. }, { 200., 200. }, { right_min, 200. } } });

    TriangleMesh mesh = cube(20);
    mesh.translate(20.f, 20.f, 0.f);
    Print print;
    Model model;
    init_print({ std::move(mesh) }, print, model, config, nullptr, false);
    print.apply(model, config);
    REQUIRE(print.has_wipe_tower() == (filaments == 2));
    return print.validate();
}

TEST_CASE("A prime tower is rejected when the extruders share no printable area", "[WipeTower]")
{
    SECTION("areas that overlap under the tower accept it") {
        CHECK_THAT(validate_on_two_nozzle_areas(150., 10., 2).string, Catch::Matchers::Equals(std::string()));
    }
    SECTION("a tower outside the shared area is told so") {
        CHECK_THAT(validate_on_two_nozzle_areas(150., 120., 2).string, Catch::Matchers::ContainsSubstring("partially outside"));
    }
    SECTION("areas that only touch leave the tower nowhere to go") {
        const std::string error = validate_on_two_nozzle_areas(100., 100., 2).string;
        CHECK_THAT(error, Catch::Matchers::ContainsSubstring("share no common area"));
        CHECK_THAT(error, !Catch::Matchers::ContainsSubstring("partially outside"));
    }
    SECTION("one filament inside its nozzle's area needs no tower and is accepted") {
        CHECK_THAT(validate_on_two_nozzle_areas(100., 100., 1).string, Catch::Matchers::Equals(std::string()));
    }
}

TEST_CASE("Only a cone wall gives the tower a stabilization cone", "[WipeTower]")
{
    // The cone angle stays in the config for every wall type, but only a cone wall prints the
    // cone. A 120 mm object makes the tower tall enough that a 30 degree cone would reach the
    // thin plate in front of the tower, which the real rectangle or rib tower stays clear of.
    const std::string wall_type = GENERATE("rectangle", "rib", "cone");
    DynamicPrintConfig config = tower_estimate_config(wall_type.c_str());
    config.set_deserialize_strict({ { "wipe_tower_type",       "type2" },
                                    { "wipe_tower_cone_angle", "30" },
                                    { "wipe_tower_x",          "30" },
                                    { "wipe_tower_y",          "80" },
                                    { "layer_height",          "0.3" } });

    TriangleMesh tall = make_cube(20., 20., 120.);
    tall.translate(150.f, 150.f, 0.f);
    TriangleMesh plate = make_cube(30., 32., 2.);
    plate.translate(40.f, 30.f, 0.f);
    const double plate_max_y = 30. + 32.;

    Print print;
    Model model;
    init_print({ std::move(tall), std::move(plate) }, print, model, config, nullptr, false);
    print.apply(model, config);
    print.process();
    REQUIRE(print.has_wipe_tower());

    const BoundingBox footprint(print.first_layer_wipe_tower_corners());
    INFO("wall type " << wall_type << ", tower depth " << print.wipe_tower_data().depth << ", footprint min y "
                      << unscaled(footprint.min.y()));
    if (wall_type == "cone") {
        CHECK(unscaled(footprint.min.y()) < plate_max_y);
        CHECK(print.get_conflict_result().has_value());
    } else {
        CHECK(unscaled(footprint.min.y()) > plate_max_y);
        CHECK_FALSE(print.get_conflict_result().has_value());
    }
}

TEST_CASE("Without sparse layers the filament change starts at the tallest printed layer", "[WipeTower]")
{
    // Filament 2 on top surfaces only, so the layers between the short cube's top and the tall
    // cube's top have no toolchange and the tower skips them: at the tall cube's top it is still
    // about 2 mm high. A custom change_filament_gcode may travel anywhere, and so may the firmware
    // Tn of a switch to another physical extruder, so neither may start that low.
    const std::string tower_type   = GENERATE("type1", "type2");
    const bool        two_nozzles  = GENERATE(false, true);
    const bool        custom_macro = GENERATE(true, false);
    DynamicPrintConfig config = multifilament_config(2, {
        { "top_surface_filament_id",     2     },
        { "enable_prime_tower",          true  },
        { "wipe_tower_type",             tower_type },
        { "wipe_tower_no_sparse_layers", true  },
        { "wipe_tower_x",                30    },
        { "wipe_tower_y",                30    },
        { "layer_height",                0.2   },
        { "change_filament_gcode",       custom_macro ? "; TOOLCHANGE_MARK\n" : "" },
        { "gcode_comments",              true  },
        { "timelapse_type",              "0"   },
        { "enable_wrapping_detection",   false },
        { "raft_layers",                 "0"   } });
    if (two_nozzles) {
        config.set_num_extruders(2);
        config.set_deserialize_strict({
            { "single_extruder_multi_material", false },
            { "nozzle_diameter",                "0.4,0.4" },
            { "printer_extruder_id",            "1,2" },
            { "printer_extruder_variant",       "Direct Drive Standard,Direct Drive Standard" },
            { "extruder_printable_height",      "0,0" },
            { "filament_map_mode",              "Manual" },
            { "filament_map",                   "1,2" } });
        size_flush_to_nozzles(config);
    }

    const double short_height = 2., tall_height = 10.;
    TriangleMesh tall = make_cube(10., 10., tall_height);
    tall.translate(120.f, 120.f, 0.f);
    TriangleMesh low = make_cube(10., 10., short_height);
    low.translate(150.f, 120.f, 0.f);

    Print print;
    Model model;
    init_print({ std::move(tall), std::move(low) }, print, model, config, nullptr, false);
    print.apply(model, config);
    const std::string gcode = Slic3r::Test::gcode(print);

    // Z where each change_filament_gcode or Tn starts, next to the highest Z of the objects
    // extruded before it; and the Z of each tower extrusion once the objects pass the short cube.
    std::vector<std::pair<double, double>> changes;
    std::vector<std::pair<double, double>> tower_extrusions;
    double object_z = 0.;
    bool   in_tower = false;
    size_t lifts    = 0;
    GCodeReader parser;
    parser.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        // Objects are tagged with the processor's ;TYPE:, the tower with its own ; FEATURE:.
        if (raw.rfind(";TYPE:", 0) == 0 || raw.rfind("; FEATURE: ", 0) == 0)
            in_tower = raw.find("Prime tower") != std::string_view::npos;
        else if (line.extruding(self) && (line.has_x() || line.has_y())) { // not an unretract
            if (!in_tower)
                object_z = std::max(object_z, double(self.z()));
            // Above the tall cube is the final unload, printed over the finished parts on purpose.
            else if (object_z > short_height + EPSILON && self.z() <= tall_height + EPSILON)
                tower_extrusions.emplace_back(self.z(), object_z);
        } else if (raw.find("; TOOLCHANGE_MARK") != std::string_view::npos
                   || (raw.size() > 1 && raw[0] == 'T' && raw[1] >= '0' && raw[1] <= '9'))
            changes.emplace_back(self.z(), object_z);
        if (raw.find("Restore layer Z before toolchange") != std::string_view::npos)
            ++lifts;
    });
    INFO(tower_type << (two_nozzles ? ", two nozzles" : ", one nozzle") << (custom_macro ? ", custom macro" : ", empty macro"));

    if (!custom_macro && !two_nozzles) {
        // Nothing travels during the change, so the toolhead stays down at the tower.
        CHECK(lifts == 0);
    } else {
        size_t above_short = 0;
        for (const auto &[change_z, printed_z] : changes) {
            if (printed_z <= short_height + EPSILON)
                continue;
            ++above_short;
            INFO("toolchange at Z " << change_z << ", printed up to Z " << printed_z);
            CHECK(change_z >= printed_z - EPSILON);
        }
        // The tall cube's top surface needs at least one change above the short cube.
        CHECK(above_short > 0);
    }

    // Every lift has to come back down: the tower keeps printing at its compacted height.
    REQUIRE_FALSE(tower_extrusions.empty());
    for (const auto &[tower_z, printed_z] : tower_extrusions) {
        INFO("tower extrusion at Z " << tower_z << ", printed up to Z " << printed_z);
        CHECK(tower_z < printed_z - EPSILON);
    }
}

// Two cubes at 0.2 mm layers with precise Z height on: the 20 mm cube stays on the 0.2 mm grid, and
// precise Z height spreads the other's gap to `short_height` over its last five layers, moving them
// off the grid. Slices and exports the plate; the emitter throws if it loses step with the tower.
static std::string slice_precise_z_pair(DynamicPrintConfig config, const char *tower_type, double short_height, Print &print,
                                        const std::vector<std::vector<ConfigBase::SetDeserializeItem>> *overrides = nullptr)
{
    // The default position puts the 50 mm tower plus its 3 mm brim past the 200 mm test bed.
    config.set_deserialize_strict({ { "precise_z_height", "1" }, { "wipe_tower_type", tower_type },
                                    { "wipe_tower_x", "130" }, { "wipe_tower_y", "140" } });
    Model model;
    init_print({ cube(20), make_cube(20, 20, short_height) }, print, model, config, overrides);
    print.apply(model, config); // see slice_with_prime_tower
    REQUIRE(print.has_wipe_tower());
    std::string out;
    REQUIRE_NOTHROW(out = gcode(print));
    CHECK_FALSE(out.empty());
    return out;
}

// Z of every extruding move under the tower's feature tag.
static std::vector<double> tower_extrusion_z(const std::string &gcode)
{
    std::vector<double> zs;
    bool                in_tower = false;
    GCodeReader         parser;
    parser.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw.rfind(";TYPE:", 0) == 0 || raw.rfind("; FEATURE: ", 0) == 0)
            in_tower = raw.find("Prime tower") != std::string_view::npos;
        else if (in_tower && line.extruding(self) && (line.has_x() || line.has_y()))
            zs.emplace_back(self.z());
    });
    return zs;
}

static size_t count_joined_layers(const Print &print)
{
    size_t joined = 0;
    for (const LayerTools &lt : print.wipe_tower_data().tool_ordering.layer_tools())
        joined += lt.joins_wipe_tower_layer_below() ? 1 : 0;
    return joined;
}

TEST_CASE("A layer less than the minimum layer height above another prints its tool changes on the tower layer below", "[WipeTower]")
{
    // Both filaments print on every layer of both cubes, so every off-grid layer changes tools. At
    // 10.004 mm the last five layers grow by 0.0008 mm each and sit 0.0008 to 0.004 mm above the 20 mm
    // cube's; at 10.15 mm they shrink by 0.01 mm each, leaving the 20 mm cube's layers 0.01 to 0.05 mm
    // above them. All of that is under the 0.07 mm minimum layer height. A purge sized for a 0.0008 mm
    // layer is 100 / (0.0008 * 50) = 2500 mm deep, for a 0.05 mm one 40 mm; on a 0.19 mm layer it is
    // about 10.5 mm, and a joined layer holds two.
    const char  *tower_type   = GENERATE("type1", "type2");
    const double short_height = GENERATE(10.004, 10.15);
    DynamicPrintConfig config = tower_estimate_config("rectangle");
    config.set_deserialize_strict({ { "min_layer_height", "0.07" } });

    Print print;
    const std::string out = slice_precise_z_pair(config, tower_type, short_height, print);

    CHECK(count_joined_layers(print) > 0);
    std::vector<double> tower_layer_z;
    for (const LayerTools &lt : print.wipe_tower_data().tool_ordering.layer_tools())
        if (lt.joins_wipe_tower_layer_below())
            CHECK(lt.print_z - lt.wipe_tower_print_z < 0.07);
        else if (lt.has_wipe_tower)
            tower_layer_z.emplace_back(lt.print_z);
    CHECK(print.wipe_tower_data().depth < 30.f);

    // A joined layer's purges go down to the tower layer they join, so the tower is only ever
    // extruded at its own layers' z, never up to 0.05 mm above one (G-code Z has 3 decimals).
    const std::vector<double> zs = tower_extrusion_z(out);
    REQUIRE_FALSE(zs.empty());
    size_t off_layer = 0;
    for (double z : zs)
        if (std::none_of(tower_layer_z.begin(), tower_layer_z.end(), [z](double t) { return std::abs(z - t) < 0.002; }))
            ++off_layer;
    CHECK(off_layer == 0);

    // The nozzle goes below the object layer only over the tower: descending anywhere else drags it
    // through the layer just printed.
    BoundingBox tower_box(print.first_layer_wipe_tower_corners());
    tower_box.offset(scaled(5.));
    size_t descents = 0, off_tower = 0;
    double layer_z  = 0.;
    GCodeReader parser;
    parser.parse_buffer(out, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw.rfind(";Z:", 0) == 0)
            layer_z = std::stod(std::string(raw.substr(3)));
        else if (line.has_z() && ! line.has_x() && ! line.has_y() && line.z() < layer_z - 1e-3) {
            ++descents;
            if (! tower_box.contains(Point(scaled(self.x()), scaled(self.y())))) {
                INFO("descent to Z " << line.z() << " at X " << self.x() << " Y " << self.y() << ", layer Z " << layer_z);
                ++off_tower;
            }
        }
    });
    CHECK(descents > 0);
    CHECK(off_tower == 0);
}

TEST_CASE("Layers sliced at the printer's minimum layer height keep their own tower layers", "[WipeTower]")
{
    // 0.08 mm layers summed in floating point sit 0.0799999 mm apart now and then, just under the
    // 0.08 mm minimum. Those are whole layers, not off-grid ones: none may join the layer below.
    const char *tower_type = GENERATE("type1", "type2");
    DynamicPrintConfig config = tower_estimate_config("rectangle");
    config.set_deserialize_strict({ { "layer_height", "0.08" }, { "min_layer_height", "0.08" }, { "wipe_tower_type", tower_type },
                                    { "wipe_tower_x", "130" }, { "wipe_tower_y", "140" } });

    Print print;
    Model model;
    init_print({ cube(20) }, print, model, config);
    print.apply(model, config); // see slice_with_prime_tower
    REQUIRE(print.has_wipe_tower());
    REQUIRE_NOTHROW(gcode(print));
    CHECK(count_joined_layers(print) == 0);
}

TEST_CASE("A joined layer that keeps its filament leaves finishing the tower layer to the one that changed", "[WipeTower]")
{
    // The 20 mm cube prints both filaments on every layer, the short one only `filament`. Whenever the
    // 20 mm cube's layer ends on that filament, the off-grid layer joined to it changes nothing, and the
    // tower layer's results are all taken by the time it would finish the layer.
    const char *tower_type = GENERATE("type1", "type2");
    const int   filament   = GENERATE(1, 2);
    // An unset feature filament reads as filament 1, so the short cube names its filament for each.
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides = {
        {},
        { { "extruder", filament }, { "outer_wall_filament_id", filament }, { "inner_wall_filament_id", filament },
          { "sparse_infill_filament_id", filament }, { "internal_solid_filament_id", filament },
          { "top_surface_filament_id", filament }, { "bottom_surface_filament_id", filament } } };
    const DynamicPrintConfig config = tower_estimate_config("rectangle");

    Print print;
    slice_precise_z_pair(config, tower_type, 10.004, print, &overrides);

    // At least one joined layer must change no tools, or this does not test the case.
    size_t       keeps_filament = 0;
    unsigned int last           = (unsigned int) -1;
    for (const LayerTools &lt : print.wipe_tower_data().tool_ordering.layer_tools()) {
        if (lt.joins_wipe_tower_layer_below() && lt.extruders.size() == 1 && lt.extruders.front() == last)
            ++keeps_filament;
        if (! lt.extruders.empty())
            last = lt.extruders.back();
    }
    CHECK(keeps_filament > 0);
}

TEST_CASE("Smooth timelapse prints each tower layer's wall once when a layer joins it", "[WipeTower]")
{
    // Smooth timelapse prints a tower on every layer even with one filament, and the Type 1 tower opens
    // each of its layers with the timelapse wall. A layer joined to the one below must not print it again.
    DynamicPrintConfig config = tower_estimate_config("rectangle", 1);
    config.set_deserialize_strict({ { "timelapse_type", "1" } });

    Print print;
    slice_precise_z_pair(config, "type1", 10.004, print);
    CHECK(count_joined_layers(print) > 0);
}

struct TowerSize
{
    double width  = 0.;
    double depth  = 0.;
    double height = 0.;
};

// Two nozzles and two cubes: the short one has filament 2 on its outer walls, so every layer up to its
// top changes tools, and the tall one has filament 2 on its top surface only, so above the short cube
// the tower is sparse and, with sparse layers skipped, prints its last tool changes compacted far below
// the object layer.
static std::string slice_side_scrape(const char *tower_type, const char *wall_type, bool skip_sparse,
                                     std::vector<ConfigBase::SetDeserializeItem> extra, TowerSize *tower = nullptr,
                                     double low_part_layer_height = 0.)
{
    DynamicPrintConfig config = multifilament_config(2, {
        { "enable_prime_tower",          true  },
        { "wipe_tower_type",             tower_type },
        { "wipe_tower_wall_type",        wall_type },
        { "wipe_tower_no_sparse_layers", skip_sparse },
        { "wipe_tower_x",                30    },
        { "wipe_tower_y",                30    },
        { "layer_height",                0.2   },
        { "initial_layer_print_height",  0.2   },
        { "gcode_comments",              true  },
        { "timelapse_type",              "0"   },
        { "enable_wrapping_detection",   false },
        { "raft_layers",                 "0"   } });
    config.set_num_extruders(2);
    config.set_deserialize_strict({
        { "single_extruder_multi_material", false },
        { "nozzle_diameter",                "0.4,0.4" },
        { "printer_extruder_id",            "1,2" },
        { "printer_extruder_variant",       "Direct Drive Standard,Direct Drive Standard" },
        { "extruder_printable_height",      "0,0" },
        { "filament_map_mode",              "Manual" },
        { "filament_map",                   "1,2" } });
    size_flush_to_nozzles(config);
    for (const ConfigBase::SetDeserializeItem &item : extra)
        config.set_deserialize_strict(item.opt_key, item.opt_value, item.append);

    auto filaments = [](int walls, int top) {
        return std::vector<ConfigBase::SetDeserializeItem>{
            { "extruder", 1 }, { "outer_wall_filament_id", walls }, { "inner_wall_filament_id", 1 },
            { "sparse_infill_filament_id", 1 }, { "internal_solid_filament_id", 1 },
            { "top_surface_filament_id", top }, { "bottom_surface_filament_id", 1 } };
    };
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> overrides = { filaments(1, 2), filaments(2, 1) };

    TriangleMesh tall = make_cube(10., 10., 8.);
    tall.translate(120.f, 120.f, 0.f);
    TriangleMesh low = make_cube(10., 10., 3.);
    low.translate(150.f, 120.f, 0.f);

    Print print;
    Model model;
    init_print({ std::move(tall), std::move(low) }, print, model, config, &overrides, false);
    if (low_part_layer_height > 0.)
        for (ModelObject *object : model.objects) {
            DynamicPrintConfig range;
            range.set_key_value("layer_height", new ConfigOptionFloat(low_part_layer_height));
            object->layer_config_ranges[{ 0., 3. }].assign_config(std::move(range));
        }
    print.apply(model, config);
    std::string gcode = Slic3r::Test::gcode(print);
    if (tower != nullptr)
        *tower = { print.wipe_tower_data().width, print.wipe_tower_data().depth, print.wipe_tower_data().height };
    return gcode;
}

struct SideScrape
{
    double marker_z = 0.; // Z when the scrape starts, after the tool change
    double low_z    = 0.; // lowest Z of the descent
    double low_x    = 0.; // X where the nozzle descends
    double top_z    = 0.; // Z the diagonal rises to
    double wipe_z   = -1.; // Z of the first tower extrusion after the scrape
    double low_y    = 0.; // Y where the nozzle descends
    double entry_x  = 0.; // where the nozzle is when the scrape starts
    double min_x    = 0.; // X range covered by the scrape, back to the entry included
    double max_x    = 0.;
    bool   extrudes = false;
};

static std::vector<SideScrape> side_scrapes(const std::string &gcode, double &tower_min_x, double &tower_max_x)
{
    std::vector<SideScrape> scrapes;
    bool in_scrape = false, in_tower = false, waiting_wipe = false;
    tower_min_x = std::numeric_limits<double>::max();
    tower_max_x = std::numeric_limits<double>::lowest();
    GCodeReader parser;
    parser.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw.rfind(";TYPE:", 0) == 0 || raw.rfind("; FEATURE: ", 0) == 0)
            in_tower = raw.find("Prime tower") != std::string_view::npos;
        if (raw.find("; CP TOOLCHANGE SIDE SCRAPE") != std::string_view::npos) {
            SideScrape s;
            s.marker_z = s.low_z = s.top_z = self.z();
            s.entry_x = s.min_x = s.max_x = self.x();
            scrapes.push_back(s);
            in_scrape = true;
            return;
        }
        if (in_scrape) {
            if (line.has_e() || raw.find("Force restore layer Z") != std::string_view::npos) {
                in_scrape    = false;
                waiting_wipe = true;
            } else {
                SideScrape &s = scrapes.back();
                s.extrudes |= line.extruding(self);
                const double x = line.has_x() ? line.x() : self.x();
                s.min_x = std::min(s.min_x, x);
                s.max_x = std::max(s.max_x, x);
                if (line.has_z()) {
                    if (line.z() < s.low_z) {
                        s.low_z = line.z();
                        s.low_x = x;
                        s.low_y = line.has_y() ? line.y() : self.y();
                    }
                    s.top_z = line.z();
                }
                return;
            }
        }
        if (in_tower && line.extruding(self) && (line.has_x() || line.has_y())) {
            if (waiting_wipe) {
                scrapes.back().wipe_z = self.z();
                waiting_wipe          = false;
            }
            if (self.z() > 0.2 + EPSILON) {
                tower_min_x = std::min(tower_min_x, double(line.has_x() ? line.x() : self.x()));
                tower_max_x = std::max(tower_max_x, double(line.has_x() ? line.x() : self.x()));
            }
        }
    });
    return scrapes;
}

// Y extent of the tower extrusions on each layer, keyed by Z in hundredths of a millimetre.
static std::map<long, double> tower_depth_per_layer(const std::string &gcode)
{
    std::map<long, std::pair<double, double>> extent;
    bool in_tower = false;
    GCodeReader parser;
    parser.parse_buffer(gcode, [&](GCodeReader &self, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw.rfind(";TYPE:", 0) == 0 || raw.rfind("; FEATURE: ", 0) == 0)
            in_tower = raw.find("Prime tower") != std::string_view::npos;
        if (!in_tower || !line.extruding(self) || !line.has_y())
            return;
        const double from = self.y(), to = line.y();
        auto [layer, inserted] = extent.try_emplace(std::lround(self.z() * 100.), std::min(from, to), std::max(from, to));
        layer->second.first  = std::min({ layer->second.first, from, to });
        layer->second.second = std::max({ layer->second.second, from, to });
    });
    std::map<long, double> depths;
    for (const auto &[z, range] : extent)
        depths[z] = range.second - range.first;
    return depths;
}

TEST_CASE("The Type 2 side scrape descends outside the tower without extruding", "[WipeTower]")
{
    const char *wall_type   = GENERATE("rectangle", "rib", "cone");
    const bool  skip_sparse = GENERATE(false, true);
    const std::string gcode = slice_side_scrape("type2", wall_type, skip_sparse, { { "prime_tower_side_scrape", true } });
    INFO(wall_type << (skip_sparse ? ", sparse layers skipped" : ""));

    CHECK(gcode.find("toolchange_z") == std::string::npos);
    double tower_min_x = 0., tower_max_x = 0.;
    const std::vector<SideScrape> scrapes = side_scrapes(gcode, tower_min_x, tower_max_x);
    REQUIRE_FALSE(scrapes.empty());
    const double centre_x = 0.5 * (tower_min_x + tower_max_x);
    for (const SideScrape &s : scrapes) {
        INFO("scrape from Z " << s.marker_z << " down to Z " << s.low_z << " at X " << s.low_x << ", up to Z " << s.top_z
                              << ", next tower extrusion at Z " << s.wipe_z);
        CHECK_FALSE(s.extrudes);
        CHECK(s.low_z < s.top_z - EPSILON);
        CHECK(s.low_z >= 0.2 + 0.4 - EPSILON);
        CHECK(s.top_z <= s.marker_z + EPSILON);
        // The diagonal ends at the height the tower is printed at, also on a compacted tower.
        CHECK(std::abs(s.wipe_z - s.top_z) < 0.002);
        if (std::string(wall_type) == "rectangle")
            CHECK((s.low_x < tower_min_x || s.low_x > tower_max_x));
        // The scrape uses the wall nearest to where the nozzle enters and never crosses the tower to reach it.
        INFO("entry at X " << s.entry_x << ", scrape between X " << s.min_x << " and " << s.max_x << ", tower centre X " << centre_x);
        if (s.entry_x > centre_x) {
            CHECK(s.low_x > centre_x);
            CHECK(s.min_x > centre_x);
        } else {
            CHECK(s.low_x < centre_x);
            CHECK(s.max_x < centre_x);
        }
    }
}

TEST_CASE("The side scrape is skipped while the cone reaches the wall at the bottom of the descent", "[WipeTower]")
{
    // A narrow tower with a wide cone: the cone passes the side walls on the low layers and falls inside them
    // higher up, where the scrape still runs.
    const std::vector<ConfigBase::SetDeserializeItem> narrow = {
        { "prime_tower_side_scrape", true }, { "prime_tower_width", 10. }, { "wipe_tower_cone_angle", 90. } };
    TowerSize tower;
    const std::string cone_gcode = slice_side_scrape("type2", "cone", false, narrow, &tower);
    const std::string rect_gcode = slice_side_scrape("type2", "rectangle", false, narrow);

    double tower_min_x = 0., tower_max_x = 0.;
    const std::vector<SideScrape> cone_scrapes = side_scrapes(cone_gcode, tower_min_x, tower_max_x);
    const std::vector<SideScrape> rect_scrapes = side_scrapes(rect_gcode, tower_min_x, tower_max_x);
    const double support_scale = WipeTower2::get_wipe_tower_cone_base(tower.width, tower.height, tower.depth, 90.).second;
    auto cone_half_width = [&](double z) { return std::tan(Geometry::deg2rad(45.)) * (tower.height - z) / support_scale; };
    INFO("tower " << tower.width << " x " << tower.depth << " x " << tower.height << ", cone scale " << support_scale << ", "
                  << cone_scrapes.size() << " scrapes with the cone and " << rect_scrapes.size() << " without");

    REQUIRE_FALSE(cone_scrapes.empty());
    CHECK(cone_scrapes.size() < rect_scrapes.size());
    REQUIRE(cone_half_width(0.6) > 0.5 * tower.width);
    for (const SideScrape &s : cone_scrapes) {
        INFO("scrape down to Z " << s.low_z << ", cone half width there " << cone_half_width(s.low_z));
        CHECK(cone_half_width(s.low_z) < 0.5 * tower.width);
    }
    for (const SideScrape &s : rect_scrapes)
        if (cone_half_width(s.low_z) < 0.5 * tower.width - 0.05)
            CHECK(std::any_of(cone_scrapes.begin(), cone_scrapes.end(),
                              [&s](const SideScrape &c) { return std::abs(c.marker_z - s.marker_z) < EPSILON; }));
}

TEST_CASE("The side scrape spreads its start points along each wall by the point spacing", "[WipeTower]")
{
    // Start points per wall, in the order they are used, rounded to 0.01 mm.
    auto starts_per_wall = [](double spacing) {
        const std::string gcode = slice_side_scrape("type2", "rectangle", false,
            { { "prime_tower_side_scrape", true }, { "prime_tower_side_scrape_point_spacing", spacing } });
        double tower_min_x = 0., tower_max_x = 0.;
        const std::vector<SideScrape> scrapes = side_scrapes(gcode, tower_min_x, tower_max_x);
        std::map<bool, std::vector<long>> starts;
        for (const SideScrape &s : scrapes)
            starts[s.low_x > 0.5 * (tower_min_x + tower_max_x)].push_back(std::lround(s.low_y * 100.));
        return starts;
    };
    auto distinct = [](const std::vector<long> &ys) { return std::set<long>(ys.begin(), ys.end()).size(); };

    // The straight part of these walls is little more than 1 mm long, so the sparse grid is halved until two points fit.
    const std::map<bool, std::vector<long>> dense = starts_per_wall(0.1);
    const std::map<bool, std::vector<long>> sparse = starts_per_wall(50.);
    size_t walls_checked = 0;
    for (const auto &[right, ys] : dense) {
        INFO((right ? "right" : "left") << " wall, " << ys.size() << " scrapes");
        if (ys.size() < 3)
            continue;
        ++walls_checked;
        CHECK(distinct(ys) >= 3);
        // Consecutive scrapes on one wall never start at the same spot.
        for (size_t i = 1; i < ys.size(); ++i)
            CHECK(ys[i] != ys[i - 1]);
        const auto sparse_wall = sparse.find(right);
        REQUIRE(sparse_wall != sparse.end());
        REQUIRE(sparse_wall->second.size() == ys.size());
        CHECK(distinct(ys) > distinct(sparse_wall->second));
    }
    REQUIRE(walls_checked > 0);
}

TEST_CASE("The side scrape keeps its start points on one grid in bed coordinates while the tower depth changes", "[WipeTower]")
{
    const char      *wall_type = GENERATE("rectangle", "rib");
    constexpr double spacing   = 1.5;
    // Where only one point fits the straight part of the wall, the grid is halved, down to 0.1 mm.
    constexpr double finest_spacing = spacing / 8.;
    // Thinner layers below the top of the low object need a deeper tower for the same purge than the layers above.
    const std::string gcode = slice_side_scrape("type2", wall_type, false,
        { { "prime_tower_side_scrape", true }, { "prime_tower_side_scrape_point_spacing", spacing } }, nullptr, 0.1);
    INFO(wall_type << " wall");

    double tower_min_x = 0., tower_max_x = 0.;
    const std::vector<SideScrape> scrapes = side_scrapes(gcode, tower_min_x, tower_max_x);
    const std::map<long, double>  depths  = tower_depth_per_layer(gcode);
    std::set<long>                       scrape_depths;
    std::map<bool, std::vector<double>>  starts;
    for (const SideScrape &s : scrapes) {
        const auto depth = depths.find(std::lround(s.wipe_z * 100.));
        REQUIRE(depth != depths.end());
        scrape_depths.insert(std::lround(depth->second * 10.));
        starts[s.low_x > 0.5 * (tower_min_x + tower_max_x)].push_back(s.low_y);
    }
    INFO(scrapes.size() << " scrapes on layers with " << scrape_depths.size() << " different tower depths");
    REQUIRE(scrape_depths.size() >= 2);

    size_t walls_checked = 0;
    for (const auto &[right, ys] : starts) {
        INFO((right ? "right" : "left") << " wall, " << ys.size() << " scrapes");
        if (ys.size() < 2)
            continue;
        ++walls_checked;
        std::set<long> distinct;
        for (size_t i = 0; i < ys.size(); ++i) {
            INFO("scrape " << i << " starts at Y " << ys[i] << ", the first one at Y " << ys.front());
            distinct.insert(std::lround(ys[i] * 100.));
            const double steps = (ys[i] - ys.front()) / finest_spacing;
            CHECK(std::abs(steps - std::round(steps)) * finest_spacing < 0.02);
            if (i > 0)
                CHECK(std::abs(ys[i] - ys[i - 1]) > 0.01);
        }
        CHECK(distinct.size() >= 2);
    }
    REQUIRE(walls_checked > 0);
}

TEST_CASE("The side scrape changes nothing while it is off or the tower is Type 1", "[WipeTower]")
{
    const std::vector<ConfigBase::SetDeserializeItem> tuned = {
        { "prime_tower_side_scrape_length", 5. }, { "prime_tower_side_scrape_height", 3. },
        { "prime_tower_side_scrape_speed", 50. }, { "prime_tower_side_scrape_wall_gap", 1. },
        { "prime_tower_side_scrape_point_spacing", 3. }, { "prime_tower_side_scrape_along_length", 4. } };
    std::vector<ConfigBase::SetDeserializeItem> tuned_off = tuned;
    tuned_off.push_back({ "prime_tower_side_scrape", false });

    // The config block lists the tuned values and the header carries a timestamp and object ids.
    auto moves = [](const std::string &gcode) {
        return std::regex_replace(gcode.substr(0, gcode.find("; CONFIG_BLOCK_START")), std::regex("; generated by .*| id:\\d+"), "");
    };
    const std::string baseline = slice_side_scrape("type2", "rib", false, {});
    CHECK(baseline.find("SIDE SCRAPE") == std::string::npos);
    CHECK(moves(slice_side_scrape("type2", "rib", false, tuned_off)) == moves(baseline));

    std::vector<ConfigBase::SetDeserializeItem> type1_on = tuned;
    type1_on.push_back({ "prime_tower_side_scrape", true });
    CHECK(slice_side_scrape("type1", "rib", false, type1_on).find("SIDE SCRAPE") == std::string::npos);
}

TEST_CASE("The tower keep-out grows by the side scrape reach only when a Type 2 scrape can run", "[WipeTower]")
{
    auto margin = [](std::vector<ConfigBase::SetDeserializeItem> items) {
        DynamicPrintConfig dyn = DynamicPrintConfig::full_print_config();
        for (const ConfigBase::SetDeserializeItem &item : items)
            dyn.set_deserialize_strict(item.opt_key, item.opt_value, item.append);
        PrintConfig config;
        config.apply(dyn, true);
        return WipeTower2::side_scrape_margin(config);
    };
    const std::vector<ConfigBase::SetDeserializeItem> on = {
        { "wipe_tower_type", "type2" }, { "single_extruder_multi_material", false }, { "nozzle_diameter", "0.4" },
        { "prime_tower_side_scrape", true }, { "prime_tower_side_scrape_length", 2. }, { "prime_tower_side_scrape_wall_gap", 0.2 } };

    CHECK_THAT(margin(on), Catch::Matchers::WithinAbs(2.6, 1e-6));
    auto with = [&on](ConfigBase::SetDeserializeItem item) {
        std::vector<ConfigBase::SetDeserializeItem> items = on;
        items.push_back(item);
        return items;
    };
    // A negative gap only pulls the end of the diagonal in; the descent still starts outside the wall.
    CHECK_THAT(margin(with({ "prime_tower_side_scrape_wall_gap", -1. })), Catch::Matchers::WithinAbs(2.4, 1e-6));
    CHECK(margin(with({ "prime_tower_side_scrape", false })) == 0.);
    CHECK(margin(with({ "wipe_tower_type", "type1" })) == 0.);
    CHECK(margin(with({ "single_extruder_multi_material", true })) == 0.);
}

TEST_CASE("The prime tower speed factor curve parses comma-separated factors", "[WipeTower]")
{
    CHECK(WipeTower2::parse_speed_factor_curve("").empty());
    CHECK(WipeTower2::parse_speed_factor_curve("0.5, 1,2") == std::vector<float>{ 0.5f, 1.f, 2.f });
    CHECK(WipeTower2::parse_speed_factor_curve("0.01,5") == std::vector<float>{ 0.01f, 5.f });
    CHECK(WipeTower2::parse_speed_factor_curve("0,33,0,375").empty());
    CHECK(WipeTower2::parse_speed_factor_curve("0.5,6").empty());
    CHECK(WipeTower2::parse_speed_factor_curve("0.5,abc").empty());
    CHECK(WipeTower2::parse_speed_factor_curve("0.5;1").empty());
    CHECK(WipeTower2::parse_speed_factor_curve(" ").empty());
}

TEST_CASE("Without a speed factor curve the purge keeps the built-in ramp", "[WipeTower]")
{
    const float target = 6000.f;
    std::vector<float> speeds;
    float speed = 0.f;
    for (int line = 0; line < 7; ++line)
        speeds.push_back(speed = WipeTower2::purge_line_speed({}, line, speed, target));
    const std::vector<float> ramp{ 0.33f * target, 0.375f * target, 0.458f * target, 0.875f * target,
                                   0.875f * target + 50.f, 0.875f * target + 100.f, 0.875f * target + 150.f };
    CHECK(speeds == ramp);
    CHECK(WipeTower2::purge_line_speed({}, 4, target, target) == target);
}

TEST_CASE("A speed factor curve sets each purge line's speed and repeats its last factor", "[WipeTower]")
{
    const std::vector<float> curve{ 0.2f, 0.6f, 1.5f };
    CHECK_THAT(WipeTower2::purge_line_speed(curve, 0, 0.f, 1000.f), Catch::Matchers::WithinAbs(200., 1e-3));
    CHECK_THAT(WipeTower2::purge_line_speed(curve, 1, 200.f, 1000.f), Catch::Matchers::WithinAbs(600., 1e-3));
    CHECK_THAT(WipeTower2::purge_line_speed(curve, 2, 600.f, 1000.f), Catch::Matchers::WithinAbs(1500., 1e-3));
    CHECK_THAT(WipeTower2::purge_line_speed(curve, 9, 1500.f, 1000.f), Catch::Matchers::WithinAbs(1500., 1e-3));
}

// Per toolchange wipe of the wipe tower regions, the feedrates of its extruding XY moves, without
// consecutive repeats: the tower writer only emits F when it changes.
static std::vector<std::vector<double>> toolchange_wipe_feedrates(const std::string &tower)
{
    std::vector<std::vector<double>> wipes;
    bool in_wipe = false;
    std::istringstream lines(tower);
    for (std::string line; std::getline(lines, line);) {
        if (line.rfind("; CP", 0) == 0) {
            in_wipe = line.rfind("; CP TOOLCHANGE WIPE", 0) == 0;
            if (in_wipe)
                wipes.emplace_back();
            continue;
        }
        if (! in_wipe || line.rfind("G1", 0) != 0)
            continue;
        std::istringstream tokens(line);
        bool   has_xy = false;
        double e = 0., f = 0.;
        for (std::string token; tokens >> token;) {
            if (token[0] == 'X' || token[0] == 'Y')
                has_xy = true;
            else if (token[0] == 'E')
                e = string_to_double_decimal_point(std::string_view(token).substr(1));
            else if (token[0] == 'F')
                f = string_to_double_decimal_point(std::string_view(token).substr(1));
        }
        if (has_xy && e > 0. && f > 0. && (wipes.back().empty() || std::abs(wipes.back().back() - f) > 0.5))
            wipes.back().push_back(f);
    }
    return wipes;
}

TEST_CASE("The Type 2 tower prints its toolchange wipes at the speed factor curve", "[WipeTower]")
{
    auto wipe_feedrates = [](const char *curve) {
        DynamicPrintConfig config = wipe_tower_toolchange_config("marlin");
        config.set_deserialize_strict({ { "wipe_tower_type", "type2" },
                                        { "filament_max_volumetric_speed", "1000,1000" },
                                        { "filament_prime_tower_speed_factor_curve", curve } });
        return toolchange_wipe_feedrates(sliced_wipe_tower(config));
    };
    const std::vector<std::vector<double>> full  = wipe_feedrates("1;1");
    const std::vector<std::vector<double>> curve = wipe_feedrates("0.3,0.6,1;0.3,0.6,1");
    REQUIRE_FALSE(full.empty());
    REQUIRE(curve.size() == full.size());
    const std::vector<double> factors{ 0.3, 0.6, 1. };
    size_t whole_ramps = 0;
    for (size_t i = 0; i < full.size(); ++i) {
        REQUIRE(full[i].size() == 1);
        REQUIRE_FALSE(curve[i].empty());
        REQUIRE(curve[i].size() <= factors.size());
        for (size_t line = 0; line < curve[i].size(); ++line)
            CHECK_THAT(curve[i][line], Catch::Matchers::WithinAbs(factors[line] * full[i].front(), 1.));
        if (curve[i].size() == factors.size())
            ++whole_ramps;
    }
    CHECK(whole_ramps > 0);
}

TEST_CASE("An empty speed factor curve leaves the Type 2 tower G-code unchanged", "[WipeTower]")
{
    DynamicPrintConfig without_curve = wipe_tower_toolchange_config("marlin");
    without_curve.set_deserialize_strict({ { "wipe_tower_type", "type2" } });
    without_curve.erase("filament_prime_tower_speed_factor_curve");
    DynamicPrintConfig with_empty_curve = without_curve;
    with_empty_curve.set_key_value("filament_prime_tower_speed_factor_curve", new ConfigOptionStrings{ "", "" });
    CHECK(sliced_wipe_tower(with_empty_curve) == sliced_wipe_tower(without_curve));
}

// The volumetric flow (mm³/s) of each extruding XY move of the toolchange wipes, from its length, its E
// and the feedrate in force. A wipe tower region starts after a travel from the model, so its first
// position and feedrate are unknown until its moves set them.
static std::vector<double> toolchange_wipe_flows(const std::string &tower, double filament_area)
{
    const std::string &region_start = GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_Start);
    std::vector<double> flows;
    bool   in_wipe = false, known_x = false, known_y = false;
    double x = 0., y = 0., f = 0.;
    std::istringstream lines(tower);
    for (std::string line; std::getline(lines, line);) {
        if (line.find(region_start) != std::string::npos) {
            in_wipe = known_x = known_y = false;
            f = 0.;
            continue;
        }
        if (line.rfind("; CP", 0) == 0) {
            in_wipe = line.rfind("; CP TOOLCHANGE WIPE", 0) == 0;
            continue;
        }
        const bool linear = line.rfind("G1", 0) == 0;
        if (! linear && line.rfind("G2", 0) != 0 && line.rfind("G3", 0) != 0)
            continue;
        std::istringstream tokens(line.substr(0, line.find(';')));
        bool   has_x = false, has_y = false;
        double nx = x, ny = y, e = 0.;
        for (std::string token; tokens >> token;) {
            const double value = token.size() > 1 ? string_to_double_decimal_point(std::string_view(token).substr(1)) : 0.;
            switch (token[0]) {
            case 'X': nx = value; has_x = true; break;
            case 'Y': ny = value; has_y = true; break;
            case 'E': e = value; break;
            case 'F': f = value; break;
            default: break;
            }
        }
        const double length = std::hypot(nx - x, ny - y);
        if (linear && in_wipe && known_x && known_y && e > 0. && f > 0. && length > 0.5)
            flows.push_back(e * filament_area / length * f / 60.);
        x = nx;
        y = ny;
        known_x = known_x || has_x;
        known_y = known_y || has_y;
    }
    return flows;
}

TEST_CASE("A fast speed factor curve keeps the toolchange wipes under the filament's max volumetric speed", "[WipeTower]")
{
    const double max_volumetric_speed = 2.;
    DynamicPrintConfig config = wipe_tower_toolchange_config("marlin");
    config.set_deserialize_strict({ { "wipe_tower_type", "type2" },
                                    { "filament_max_volumetric_speed", "2,2" },
                                    { "filament_prime_tower_speed_factor_curve", "0.3,2,5;0.3,2,5" } });
    const double diameter = config.option<ConfigOptionFloats>("filament_diameter")->get_at(0);
    const std::vector<double> flows = toolchange_wipe_flows(sliced_wipe_tower(config), M_PI * diameter * diameter / 4.);
    REQUIRE_FALSE(flows.empty());
    for (const double flow : flows)
        CHECK(flow <= max_volumetric_speed * 1.02);
    CHECK(*std::max_element(flows.begin(), flows.end()) > max_volumetric_speed * 0.9);
}

TEST_CASE("The prime tower tail slowdown leaves a visit alone at full speed", "[WipeTower]")
{
    const std::string visit = "G1 X10 Y0 E1 F3000\nG1 X20 Y0 E1\n";
    std::string gcode = visit;
    WipeTower2::apply_tail_slowdown(gcode, 10.f, 1.f, 1.f, 1.f, Vec2f::Zero(), Vec2f::Zero());
    CHECK(gcode == visit);
}

TEST_CASE("The prime tower tail slowdown splits the move that crosses the tail volume", "[WipeTower]")
{
    std::string gcode = "G1 X10 Y0 E1 F3000\nG1 X20 Y0 E1\nG1 E-0.8\nG1 X30 Y5\n";
    WipeTower2::apply_tail_slowdown(gcode, 0.5f, 0.5f, 1.f, 1.f, Vec2f::Zero(), Vec2f::Zero());
    CHECK(gcode == "G1 X10 Y0 E1 F3000\n"
                   "G1 X15.000 Y0.000 E0.50000\n"
                   "G1 X20.000 Y0.000 E0.50000 F1500\n"
                   "G1 E-0.8 F3000\n"
                   "G1 X30 Y5 F3000\n");
}

TEST_CASE("The prime tower tail slowdown slows every extrusion of the visit with a zero volume", "[WipeTower]")
{
    std::string gcode = "G1 X10 Y0 F9000\nG1 X20 Y0 E1 F3000\nG1 X20 Y10 E1 F2000 ; wall\nG1 X0 Y10\n";
    WipeTower2::apply_tail_slowdown(gcode, 0.f, 0.5f, 1.f, 1.f, Vec2f::Zero(), Vec2f::Zero());
    CHECK(gcode == "G1 X10 Y0 F9000\n"
                   "G1 X20 Y0 E1 F1500\n"
                   "G1 X20 Y10 E1 F1000 ; wall\n"
                   "G1 X0 Y10 F2000\n");
}

TEST_CASE("The prime tower tail slowdown slows a move from the feedrate a retraction left", "[WipeTower]")
{
    std::string gcode = "G1 X10 Y0 F600\nG1 E-0.8 F2400\nG1 X20 Y0 E1\n";
    WipeTower2::apply_tail_slowdown(gcode, 0.f, 0.5f, 1.f, 1.f, Vec2f::Zero(), Vec2f::Zero());
    CHECK(gcode == "G1 X10 Y0 F600\n"
                   "G1 E-0.8 F2400\n"
                   "G1 X20 Y0 E1 F1200\n");
}

TEST_CASE("The prime tower tail slowdown restarts from the tool change position after the placeholder", "[WipeTower]")
{
    std::string gcode = "G1 X50 Y50 F9000\n[change_filament_gcode]\nG1 X15 Y5 E1 F3000\n";
    WipeTower2::apply_tail_slowdown(gcode, 0.5f, 0.5f, 1.f, 1.f, Vec2f::Zero(), Vec2f(5.f, 5.f));
    CHECK(gcode == "G1 X50 Y50 F9000\n"
                   "[change_filament_gcode]\n"
                   "G1 X10.000 Y5.000 E0.50000 F3000\n"
                   "G1 X15.000 Y5.000 E0.50000 F1500\n");
}

TEST_CASE("The prime tower tail slowdown measures each side of the filament change with its own filament area", "[WipeTower]")
{
    const std::string visit = "G1 X10 Y0 E1 F3000\n[change_filament_gcode]\nG1 X10 Y10 E1 F3000\n";
    SECTION("thicker filament before the change") {
        std::string gcode = visit;
        WipeTower2::apply_tail_slowdown(gcode, 1.5f, 0.5f, 2.f, 1.f, Vec2f::Zero(), Vec2f(10.f, 0.f));
        CHECK(gcode == "G1 X7.500 Y0.000 E0.75000 F3000\n"
                       "G1 X10.000 Y0.000 E0.25000 F1500\n"
                       "[change_filament_gcode]\n"
                       "G1 X10 Y10 E1 F1500\n");
    }
    SECTION("thinner filament before the change") {
        std::string gcode = visit;
        WipeTower2::apply_tail_slowdown(gcode, 1.5f, 0.5f, 0.5f, 1.f, Vec2f::Zero(), Vec2f(10.f, 0.f));
        CHECK(gcode == "G1 X10 Y0 E1 F1500\n"
                       "[change_filament_gcode]\n"
                       "G1 X10 Y10 E1 F1500\n");
    }
}

TEST_CASE("The prime tower tail slowdown never writes a split point that prints as one of the move's ends", "[WipeTower]")
{
    SECTION("tail too short") {
        const std::string visit = "G1 X10 Y0 E1 F3000\n";
        std::string gcode = visit;
        WipeTower2::apply_tail_slowdown(gcode, 0.00001f, 0.5f, 1.f, 1.f, Vec2f::Zero(), Vec2f::Zero());
        CHECK(gcode == visit);
    }
    SECTION("head too short") {
        std::string gcode = "G1 X10 Y0 E1 F3000\n";
        WipeTower2::apply_tail_slowdown(gcode, 0.99996f, 0.5f, 1.f, 1.f, Vec2f::Zero(), Vec2f::Zero());
        CHECK(gcode == "G1 X10 Y0 E1 F1500\n");
    }
}

TEST_CASE("The prime tower tail slowdown slows an arc whole instead of splitting it", "[WipeTower]")
{
    const std::string command = GENERATE(std::string("G2"), std::string("G3"));
    std::string gcode = "G1 X10 Y0 E1 F3000\n" + command + " X20 Y0 I5 J0 E1\n";
    WipeTower2::apply_tail_slowdown(gcode, 0.5f, 0.5f, 1.f, 1.f, Vec2f::Zero(), Vec2f::Zero());
    CHECK(gcode == "G1 X10 Y0 E1 F3000\n" + command + " X20 Y0 I5 J0 E1 F1500\n");
}

TEST_CASE("The prime tower tail slowdown slows a commented move whole instead of splitting it", "[WipeTower]")
{
    std::string gcode = "G1 X10 Y0 E1 F3000\nG1 X20 Y0 E1 F3000 ; c\n";
    WipeTower2::apply_tail_slowdown(gcode, 0.5f, 0.5f, 1.f, 1.f, Vec2f::Zero(), Vec2f::Zero());
    CHECK(gcode == "G1 X10 Y0 E1 F3000\n"
                   "G1 X20 Y0 E1 F1500 ; c\n");
}

TEST_CASE("The prime tower tail slowdown slows a never skip move whole and keeps its tag", "[WipeTower]")
{
    const std::string tag = WipeTower::never_skip_tag();
    std::string gcode = "G1 X10 Y0 E1 F3000\nG1 X20 Y0 E1" + tag + "\n";
    WipeTower2::apply_tail_slowdown(gcode, 0.5f, 0.5f, 1.f, 1.f, Vec2f::Zero(), Vec2f::Zero());
    CHECK(gcode == "G1 X10 Y0 E1 F3000\n"
                   "G1 X20 Y0 E1" + tag + " F1500\n");
}

TEST_CASE("The prime tower tail slowdown follows the travel that joins two parts of a merged visit", "[WipeTower]")
{
    const std::string visit = "G1 X10 Y0 E1 F3000\nG1 X30 Y0 F7200\nG1 X30 Y10 E1 F2400\n";
    SECTION("tail inside the second part") {
        std::string gcode = visit;
        WipeTower2::apply_tail_slowdown(gcode, 0.5f, 0.5f, 1.f, 1.f, Vec2f::Zero(), Vec2f::Zero());
        CHECK(gcode == "G1 X10 Y0 E1 F3000\n"
                       "G1 X30 Y0 F7200\n"
                       "G1 X30.000 Y5.000 E0.50000 F2400\n"
                       "G1 X30.000 Y10.000 E0.50000 F1200\n");
    }
    SECTION("tail reaching back across the travel") {
        std::string gcode = visit;
        WipeTower2::apply_tail_slowdown(gcode, 1.5f, 0.5f, 1.f, 1.f, Vec2f::Zero(), Vec2f::Zero());
        CHECK(gcode == "G1 X5.000 Y0.000 E0.50000 F3000\n"
                       "G1 X10.000 Y0.000 E0.50000 F1500\n"
                       "G1 X30 Y0 F7200\n"
                       "G1 X30 Y10 E1 F1200\n");
    }
}

TEST_CASE("The prime tower tail slowdown does not split a move when the tail starts at its beginning", "[WipeTower]")
{
    SECTION("whole moves") {
        std::string gcode = "G1 X10 Y0 E1 F3000\nG1 X20 Y0 E1\n";
        WipeTower2::apply_tail_slowdown(gcode, 1.f, 0.5f, 1.f, 1.f, Vec2f::Zero(), Vec2f::Zero());
        CHECK(gcode == "G1 X10 Y0 E1 F3000\n"
                       "G1 X20 Y0 E1 F1500\n");
    }
    SECTION("sum of inexact moves") {
        std::string gcode = "G1 X10 Y0 E0.3 F3000\nG1 X20 Y0 E0.3\nG1 X30 Y0 E0.3\n";
        WipeTower2::apply_tail_slowdown(gcode, 0.6f, 0.5f, 1.f, 1.f, Vec2f::Zero(), Vec2f::Zero());
        CHECK(gcode == "G1 X10 Y0 E0.3 F3000\n"
                       "G1 X20 Y0 E0.3 F1500\n"
                       "G1 X30 Y0 E0.3 F1500\n");
    }
}

// Per visit to the wipe tower, its G0, G1 and arc moves as (extrudes, effective feedrate, x, y), with the visit's
// layer Z. Feedrates carry over from earlier lines, like the printer reads them. A visit starts at the wipe tower
// start tag and runs past the end tag over the tower walls printed after it, which keep the prime tower type, until
// another feature or layer starts.
struct TowerMove { bool extrudes; double e; double f; double x; double y; };
struct TowerRegion { double z; std::vector<TowerMove> moves; };
static std::vector<TowerRegion> tower_region_moves(const std::string &gcode)
{
    const std::string start_tag = ";" + GCodeProcessor::reserved_tag(GCodeProcessor::ETags::Wipe_Tower_Start);
    std::vector<TowerRegion> regions;
    bool   inside = false;
    double z = 0., f = 0., x = 0., y = 0.;
    std::istringstream lines(gcode);
    for (std::string line; std::getline(lines, line);) {
        if (line.rfind(";Z:", 0) == 0) {
            z      = string_to_double_decimal_point(std::string_view(line).substr(3));
            inside = false;
        }
        if (line.rfind(start_tag, 0) == 0) {
            inside = true;
            regions.push_back({ z, {} });
            continue;
        }
        if (line.rfind(";TYPE:", 0) == 0 && line != ";TYPE:Prime tower")
            inside = false;
        if (line.rfind("G1", 0) != 0 && line.rfind("G0", 0) != 0 && line.rfind("G2 ", 0) != 0 && line.rfind("G3 ", 0) != 0)
            continue;
        std::istringstream tokens(line.substr(0, line.find(';')));
        bool   moves = false;
        double e = 0.;
        for (std::string token; tokens >> token;) {
            const double value = token.size() > 1 ? string_to_double_decimal_point(std::string_view(token).substr(1)) : 0.;
            switch (token[0]) {
            case 'X': x = value; moves = true; break;
            case 'Y': y = value; moves = true; break;
            case 'E': e = value; break;
            case 'F': f = value; break;
            default: break;
            }
        }
        if (inside && moves)
            regions.back().moves.push_back({ e > 0., e, f, x, y });
    }
    return regions;
}

static double tower_first_layer_z(const std::vector<TowerRegion> &regions)
{
    double z = std::numeric_limits<double>::max();
    for (const TowerRegion &region : regions)
        if (region.z > 0.)
            z = std::min(z, region.z);
    return z;
}

static std::vector<TowerRegion> sliced_tower_regions(double tail_speed_factor, double tail_volume)
{
    DynamicPrintConfig config = wipe_tower_toolchange_config("marlin");
    config.set_deserialize_strict({ { "wipe_tower_type", "type2" },
                                    { "prime_tower_tail_speed_factor", std::to_string(int(tail_speed_factor)) + "%" },
                                    { "prime_tower_tail_slowdown_volume", float_to_string_decimal_point(tail_volume) } });
    const std::string gcode = slice_with_prime_tower(config);
    CHECK_THAT(wipe_tower_regions(gcode), !Catch::Matchers::ContainsSubstring("\nG1 Y"));
    return tower_region_moves(gcode);
}

TEST_CASE("The Type 2 tower slows every extrusion of each visit but the first layer's with a zero tail volume", "[WipeTower]")
{
    const std::vector<TowerRegion> full = sliced_tower_regions(100., 0.);
    const std::vector<TowerRegion> slow = sliced_tower_regions(50., 0.);
    REQUIRE(full.size() > 2);
    REQUIRE(slow.size() == full.size());
    const double first_layer_z = tower_first_layer_z(full);
    size_t slowed_regions = 0;
    for (size_t r = 0; r < full.size(); ++r) {
        REQUIRE(slow[r].moves.size() == full[r].moves.size());
        const bool first_layer = full[r].z <= first_layer_z + 1e-6;
        for (size_t m = 0; m < full[r].moves.size(); ++m) {
            const TowerMove &before = full[r].moves[m];
            const TowerMove &after  = slow[r].moves[m];
            const double expected = before.extrudes && ! first_layer ? 0.5 * before.f : before.f;
            CHECK_THAT(after.f, Catch::Matchers::WithinAbs(expected, 1.));
        }
        slowed_regions += ! first_layer;
    }
    CHECK(slowed_regions > 0);
}

TEST_CASE("The Type 2 tower slows only the last extruded volume of each visit and stays on the tower", "[WipeTower]")
{
    const double tail_volume = 1.;
    const std::vector<TowerRegion> full = sliced_tower_regions(100., 0.);
    const std::vector<TowerRegion> slow = sliced_tower_regions(50., tail_volume);
    REQUIRE(slow.size() == full.size());
    const double filament_area = M_PI / 4. * 1.75 * 1.75;
    const double first_layer_z = tower_first_layer_z(full);
    size_t checked_tails = 0;
    for (size_t r = 0; r < full.size(); ++r) {
        if (full[r].z <= first_layer_z + 1e-6)
            continue;
        double min_x = 1e9, min_y = 1e9, max_x = -1e9, max_y = -1e9, full_e = 0.;
        for (const TowerMove &move : full[r].moves) {
            min_x = std::min(min_x, move.x); max_x = std::max(max_x, move.x);
            min_y = std::min(min_y, move.y); max_y = std::max(max_y, move.y);
            full_e += move.extrudes ? move.e : 0.;
        }
        double slow_e = 0., slowed_e = 0.;
        size_t splits = 0;
        bool   in_tail = false;
        for (size_t i = 0, j = 0; j < slow[r].moves.size(); ++j) {
            REQUIRE(i < full[r].moves.size());
            const TowerMove &before = full[r].moves[i];
            const TowerMove &after  = slow[r].moves[j];
            CHECK(after.x >= min_x - 0.002);
            CHECK(after.x <= max_x + 0.002);
            CHECK(after.y >= min_y - 0.002);
            CHECK(after.y <= max_y + 0.002);
            slow_e += after.extrudes ? after.e : 0.;
            const bool split_head = std::abs(after.x - before.x) > 0.0015 || std::abs(after.y - before.y) > 0.0015;
            if (split_head) {
                REQUIRE(before.extrudes);
                REQUIRE(after.extrudes);
                CHECK_THAT(after.f, Catch::Matchers::WithinAbs(before.f, 1.));
                ++splits;
                continue;
            }
            if (after.extrudes && std::abs(after.f - 0.5 * before.f) <= 1.) {
                slowed_e += after.e;
                in_tail = true;
            } else {
                CHECK_THAT(after.f, Catch::Matchers::WithinAbs(before.f, 1.));
                CHECK_FALSE((in_tail && after.extrudes));
            }
            ++i;
        }
        CHECK(splits <= 1);
        CHECK_THAT(slow_e, Catch::Matchers::WithinAbs(full_e, 1e-3));
        if (full_e * filament_area > tail_volume + 0.01) {
            CHECK_THAT(slowed_e * filament_area, Catch::Matchers::WithinAbs(tail_volume, 0.01));
            ++checked_tails;
        }
    }
    CHECK(checked_tails > 0);
}

TEST_CASE("The travel to the Type 1 tower keeps the axis the filament change G-code does not move", "[WipeTower][Regression]")
{
    // The change G-code moves Y only, as some printers' does, so afterwards the head is still at the X
    // it had before. Both cubes sit behind the tower, within its width, so the head is always above the
    // tower then, and the travel to the wipe start on the tower's left or right side has to go round a
    // corner of the box kept clear around the tower.
    const std::string  change_gcode = "G1 Y190 F18000";
    const double       change_y     = 190.;
    DynamicPrintConfig config       = multifilament_config(2, {
        { "enable_prime_tower",        true    },
        { "wipe_tower_type",           "type1" },
        { "wipe_tower_wall_type",      "rectangle" },
        { "prime_tower_width",         40      },
        { "prime_tower_brim_width",    3       },
        { "prime_volume",              45      },
        { "prime_tower_skip_points",   true    },
        { "wipe_tower_x",              80      },
        { "wipe_tower_y",              60      },
        { "layer_height",              0.2     },
        { "change_filament_gcode",     change_gcode + "\n" },
        { "enable_arc_fitting",        false   },
        { "timelapse_type",            "0"     },
        { "enable_wrapping_detection", false   },
        { "raft_layers",               "0"     } });
    const std::vector<std::vector<ConfigBase::SetDeserializeItem>> filaments = { { { "extruder", "1" } }, { { "extruder", "2" } } };

    TriangleMesh near_cube = make_cube(10., 10., 1.);
    near_cube.translate(87.f, 105.f, 0.f);
    TriangleMesh far_cube = make_cube(10., 10., 1.);
    far_cube.translate(87.f, 125.f, 0.f);

    Print print;
    Model model;
    init_print({ std::move(near_cube), std::move(far_cube) }, print, model, config, &filaments, false);
    print.apply(model, config);
    const std::string gcode = Slic3r::Test::gcode(print);

    // For each filament change on the tower: where the head is after the change G-code, and the
    // travel moves from there to the tower's first extrusion.
    struct Change
    {
        Vec2d              head;
        std::vector<Vec2d> route;
    };
    std::vector<Change> changes;
    Vec2d               position = Vec2d::Zero();
    bool                in_route = false;
    GCodeReader         parser;
    parser.parse_buffer(gcode, [&](GCodeReader &, const GCodeReader::GCodeLine &line) {
        const std::string_view raw = line.raw();
        if (raw == change_gcode) {
            position.y() = change_y;
            changes.push_back({ position, {} });
            in_route = true;
        } else if (raw.rfind("; CP_TOOLCHANGE", 0) == 0) {
            in_route = false;
        } else if (raw.rfind(";LAYER_CHANGE", 0) == 0 || raw.rfind(";TYPE:", 0) == 0) {
            // Not a change on the tower: the first filament is loaded before anything is printed.
            if (in_route)
                changes.pop_back();
            in_route = false;
        } else if ((line.cmd_is("G0") || line.cmd_is("G1")) && (line.has_x() || line.has_y())) {
            if (line.has_x())
                position.x() = line.x();
            if (line.has_y())
                position.y() = line.y();
            if (in_route)
                changes.back().route.push_back(position);
        }
    });
    REQUIRE(changes.size() > 1);

    for (const Change &change : changes) {
        CAPTURE(change.head.x(), change.route.size());
        REQUIRE(change.route.size() >= 2);
        // The route ends with a move along X into the tower. That move starts on the side of the box.
        size_t on_side = change.route.size() - 1;
        while (on_side > 0 && std::abs(change.route[on_side - 1].y() - change.route.back().y()) < EPSILON)
            --on_side;
        const Vec2d &first   = change.route.front();
        const Vec2d &on_box  = change.route[on_side];
        CAPTURE(first.x(), first.y(), on_box.x(), on_box.y());
        // From above the tower the side of the box is out of sight, so the route goes round a corner.
        REQUIRE(on_side >= 2);
        // Its first move heads straight for that point on the side, and stops where it meets the box.
        // The route starts from the last position tracked for the head, which can be a few millimetres
        // from the head when the tower printed its wall first. That moves the first point by under 1 mm;
        // a start taken from anywhere else moves it by far more.
        const Vec2d  to_side = on_box - change.head;
        const double off_line = std::abs(cross2(to_side, Vec2d(first - change.head))) / to_side.norm();
        CHECK(off_line < 1.);
    }
}
