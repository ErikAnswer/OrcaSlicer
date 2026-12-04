#include <catch2/catch_test_macros.hpp>

#include <iterator>
#include <string>

#include "libslic3r/Model.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/TriangleMesh.hpp"
#include "slic3r/GUI/RemoteAPI/PartConfigRequest.hpp"
#include "slic3r/GUI/RemoteAPI/RemoteAPIController.hpp"

using namespace Slic3r;
using namespace Slic3r::GUI::RemoteAPI;
using json = nlohmann::json;

namespace {

constexpr int FILAMENTS = 4;

ModelVolume *add_volume(ModelObject &object, const std::string &name, ModelVolumeType type)
{
    ModelVolume *volume = object.add_volume(make_cube(10, 10, 10), type);
    volume->name        = name;
    return volume;
}

int index_of(const ModelObject &object, const ModelVolume *volume)
{
    for (size_t i = 0; i < object.volumes.size(); ++i)
        if (object.volumes[i] == volume) return int(i);
    return -1;
}

json check_settings(const json &settings, DynamicPrintConfig &config)
{
    const DynamicPrintConfig presets = DynamicPrintConfig::full_print_config();
    return volume_settings_errors(settings, config, GUI::RemoteAPI::Controller::part_settings_rules(presets, FILAMENTS, false));
}

json part_row(const ModelVolume &volume, const std::string &key)
{
    return {{"type", "part_config"}, {"volume_id", volume.id().id}, {"part", volume.name}, {"key", key}};
}

} // namespace

TEST_CASE("A part id and a settings object make a part settings request", "[RemoteAPI][PartConfig]")
{
    const PartConfigRequest request = read_part_config_request(json::parse(R"({"part_id": 42, "config": {"wall_loops": 3}})"));
    REQUIRE(request.accepted());
    CHECK(request.part_id == 42);
    CHECK(request.settings == json{{"wall_loops", 3}});
}

TEST_CASE("A part settings request of another shape is refused with a 400 reason", "[RemoteAPI][PartConfig]")
{
    const std::string bodies[]  = {R"([1, 2])",
                                   R"({"config": {"wall_loops": 3}})",
                                   R"({"part_id": -1, "config": {"wall_loops": 3}})",
                                   R"({"part_id": "42", "config": {"wall_loops": 3}})",
                                   R"({"part_id": 42})",
                                   R"({"part_id": 42, "config": {}})",
                                   R"({"part_id": 42, "config": ["wall_loops"]})"};
    const std::string reasons[] = {"body_must_be_object", "missing_part_id",       "missing_part_id",      "missing_part_id",
                                   "config_must_be_object", "config_must_be_object", "config_must_be_object"};
    for (size_t i = 0; i < std::size(bodies); ++i) {
        CAPTURE(bodies[i]);
        const PartConfigRequest request = read_part_config_request(json::parse(bodies[i]));
        CHECK_FALSE(request.accepted());
        CHECK(request.error["error"] == reasons[i]);
    }
}

TEST_CASE("The filament and per-region settings within their ranges are written into the part's settings", "[RemoteAPI][PartConfig]")
{
    DynamicPrintConfig config;
    const json errors = check_settings({{"extruder", 2}, {"wall_loops", 5}, {"sparse_infill_density", "35%"}, {"ironing_type", "top"}},
                                       config);
    CHECK(errors.empty());
    CHECK(config.opt_int("extruder") == 2);
    CHECK(config.opt_int("wall_loops") == 5);
    CHECK(config.opt_serialize("sparse_infill_density") == "35%");
    CHECK(config.opt_serialize("ironing_type") == "top");
}

TEST_CASE("Settings that a part cannot hold on its own are refused", "[RemoteAPI][PartConfig]")
{
    DynamicPrintConfig config;
    const json errors = check_settings({{"layer_height", 0.2}, {"brim_width", 5}, {"post_process", "evil.sh"}, {"no_such_key", 1}}, config);
    CHECK(errors.size() == 4);
    for (const std::string key : {"layer_height", "brim_width", "post_process", "no_such_key"}) {
        CAPTURE(key);
        CHECK(errors.value(key, std::string()) == "not_a_modifier_setting");
    }
    CHECK(config.keys().empty());
}

TEST_CASE("The filament of a part is the object's or one of the project's filaments", "[RemoteAPI][PartConfig]")
{
    for (const int extruder : {0, 1, FILAMENTS}) {
        CAPTURE(extruder);
        DynamicPrintConfig config;
        CHECK(check_settings({{"extruder", extruder}}, config).empty());
    }
    for (const int extruder : {-1, FILAMENTS + 1}) {
        CAPTURE(extruder);
        DynamicPrintConfig config;
        const json         errors = check_settings({{"extruder", extruder}}, config);
        CHECK(errors.value("extruder", std::string()) == "out_of_range: 0 (the object's) to " + std::to_string(FILAMENTS));
    }
}

TEST_CASE("A per-region setting outside its range is refused", "[RemoteAPI][PartConfig]")
{
    DynamicPrintConfig config;
    const json         errors = check_settings({{"wall_loops", -1}, {"sparse_infill_density", "150%"}}, config);
    CHECK(errors.size() == 2);
    for (const std::string key : {"wall_loops", "sparse_infill_density"}) {
        CAPTURE(key);
        CHECK(errors.value(key, std::string()).rfind("out_of_range: ", 0) == 0);
    }
}

TEST_CASE("A per-region setting whose value does not read is refused", "[RemoteAPI][PartConfig]")
{
    DynamicPrintConfig config;
    const json         errors = check_settings({{"wall_loops", "many"}, {"ironing_type", "sideways"}, {"top_shell_layers", json::array({3})}},
                                               config);
    CHECK(errors.size() == 3);
    for (const std::string key : {"wall_loops", "ironing_type", "top_shell_layers"}) {
        CAPTURE(key);
        CHECK_FALSE(errors.value(key, std::string()).empty());
    }
}

TEST_CASE("Only the refused settings are named, so the request is refused whole", "[RemoteAPI][PartConfig]")
{
    DynamicPrintConfig config;
    const json         errors = check_settings({{"wall_loops", 3}, {"extruder", 2}, {"sparse_infill_density", "150%"}}, config);
    CHECK(errors.size() == 1);
    CHECK(errors.contains("sparse_infill_density"));
}

TEST_CASE("A part settings request reaches parts and modifiers only", "[RemoteAPI][PartConfig]")
{
    Model        model;
    ModelObject &object   = *model.add_object();
    ModelVolume *part     = add_volume(object, "body", ModelVolumeType::MODEL_PART);
    ModelVolume *modifier = add_volume(object, "infill", ModelVolumeType::PARAMETER_MODIFIER);
    ModelVolume *negative = add_volume(object, "hole", ModelVolumeType::NEGATIVE_VOLUME);
    ModelVolume *enforcer = add_volume(object, "support", ModelVolumeType::SUPPORT_ENFORCER);

    CHECK(part_config_volume_index(object, part->id().id) == index_of(object, part));
    CHECK(part_config_volume_index(object, modifier->id().id) == index_of(object, modifier));
    CHECK(part_config_volume_index(object, negative->id().id) == -1);
    CHECK(part_config_volume_index(object, enforcer->id().id) == -1);
    CHECK(part_config_volume_index(object, object.id().id) == -1);
}

TEST_CASE("A part settings row follows its part by id, and by name once the ids changed", "[RemoteAPI][PartConfig]")
{
    Model        model;
    ModelObject &object   = *model.add_object();
    add_volume(object, "body", ModelVolumeType::MODEL_PART);
    ModelVolume *modifier = add_volume(object, "infill", ModelVolumeType::PARAMETER_MODIFIER);
    const json   row      = part_row(*modifier, "wall_loops");

    const int    index    = index_of(object, modifier);
    CHECK(part_config_row_volume_index(object, row, true) == index);
    CHECK(part_config_row_volume_index(object, row, false) == index);

    json renamed    = row;
    renamed["part"] = "gone";
    CHECK(part_config_row_volume_index(object, renamed, true) == index);
    CHECK(part_config_row_volume_index(object, renamed, false) == -1);

    object.delete_volume(size_t(index));
    CHECK(part_config_row_volume_index(object, row, true) == -1);
}

TEST_CASE("A part settings row cannot be followed by name when two volumes share it", "[RemoteAPI][PartConfig]")
{
    Model        model;
    ModelObject &object = *model.add_object();
    ModelVolume *first  = add_volume(object, "infill", ModelVolumeType::PARAMETER_MODIFIER);
    add_volume(object, "infill", ModelVolumeType::PARAMETER_MODIFIER);
    const json row = part_row(*first, "wall_loops");

    CHECK(part_config_row_volume_index(object, row, true) == index_of(object, first));
    CHECK(part_config_row_volume_index(object, row, false) == -2);
}

TEST_CASE("Undoing a part settings row puts the earlier override back", "[RemoteAPI][PartConfig]")
{
    DynamicPrintConfig config;
    config.set_deserialize_strict("wall_loops", "5");
    config.set_deserialize_strict("extruder", "2");
    const json row = {{"type", "part_config"}, {"key", "wall_loops"}, {"had_override", true}, {"before_raw", "3"}};

    undo_part_config_row(config, row);
    CHECK(config.opt_int("wall_loops") == 3);
    CHECK(config.opt_int("extruder") == 2);
}

TEST_CASE("Undoing a part settings row that added the override removes it", "[RemoteAPI][PartConfig]")
{
    DynamicPrintConfig config;
    config.set_deserialize_strict("wall_loops", "5");
    config.set_deserialize_strict("extruder", "2");
    const json row = {{"type", "part_config"}, {"key", "wall_loops"}, {"had_override", false}, {"before_raw", "2"}};

    undo_part_config_row(config, row);
    CHECK_FALSE(config.has("wall_loops"));
    CHECK(config.opt_int("extruder") == 2);
}

TEST_CASE("Undoing a part settings row whose earlier value no longer reads fails", "[RemoteAPI][PartConfig]")
{
    DynamicPrintConfig config;
    config.set_deserialize_strict("wall_loops", "5");
    const json row = {{"type", "part_config"}, {"key", "wall_loops"}, {"had_override", true}, {"before_raw", "many"}};

    CHECK_THROWS(undo_part_config_row(config, row));
}
