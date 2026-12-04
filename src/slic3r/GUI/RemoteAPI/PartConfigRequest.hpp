#pragma once
// What PUT /api/v1/objects/{id}/part_config takes, and what the MCP panel's undo of one of its rows puts back, with no
// GUI: the request's shape, a part's or a modifier's own settings checked as PUT /objects/{id}/config checks them
// (the caller applies them only when none is refused), the part or modifier a request or a row is about, and the
// settings an undo leaves. The tests read it as it is.
#include <cstdint>
#include <functional>
#include <string>

#include <nlohmann/json.hpp>

namespace Slic3r {
class ConfigOption;
class DynamicPrintConfig;
class ModelObject;
}

namespace Slic3r { namespace GUI { namespace RemoteAPI {

// A JSON value as config text: strings as they are, booleans as 1 / 0, numbers as written. Throws on anything else.
std::string json_value_to_config_string(const nlohmann::json &value);

// {"part_id": <id under parts or modifiers in GET /objects>, "config": {...}}; error is the 400 reply for another shape.
struct PartConfigRequest
{
    uint64_t       part_id = 0;
    nlohmann::json settings;
    nlohmann::json error;

    bool accepted() const { return error.is_null(); }
};

PartConfigRequest read_part_config_request(const nlohmann::json &body);

// What a part's or a modifier's own settings are held to: the active presets' full config (the value each one is judged
// against), the project's filament count, and the Remote API's rules for script, G-code and connection keys and for
// value ranges. presets must outlive the rules.
struct VolumeSettingsRules
{
    const DynamicPrintConfig                   *presets         = nullptr;
    int                                         filaments       = 1;
    bool                                        allow_sensitive = false;
    std::function<bool(const std::string &key)> is_sensitive;
    // false when `after` is outside the key's range, with the reason in text
    std::function<bool(const std::string &key, const ConfigOption *before, const ConfigOption &after, std::string &text)> in_range;
};

// "extruder" (1-based filament, 0 = the object's) and the per-region keys of `settings`, written into `config`.
// Returns {key: reason} for the ones refused, empty when every one passes.
nlohmann::json volume_settings_errors(const nlohmann::json &settings, DynamicPrintConfig &config, const VolumeSettingsRules &rules);

// Index in mo.volumes of the part or modifier with that id; -1 when there is none (negative volumes and support
// blockers and enforcers have no settings of their own).
int part_config_volume_index(const ModelObject &mo, uint64_t part_id);

// The part or modifier a "part_config" row is about: by id while the ids still hold (current), else by name. -1: gone;
// -2: cannot be tracked (after a reload more than one volume of the object has the name).
int part_config_row_volume_index(const ModelObject &mo, const nlohmann::json &target, bool current);

// The row's setting put back in the volume's own settings: the value it had, or no override when it had none. Throws
// when that value no longer reads.
void undo_part_config_row(DynamicPrintConfig &config, const nlohmann::json &target);

}}} // namespace Slic3r::GUI::RemoteAPI
