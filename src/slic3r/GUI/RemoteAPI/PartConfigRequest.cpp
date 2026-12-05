#include "PartConfigRequest.hpp"

#include "libslic3r/Model.hpp"
#include "libslic3r/PrintConfig.hpp"

#include <exception>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace Slic3r { namespace GUI { namespace RemoteAPI {

using nlohmann::json;

std::string json_value_to_config_string(const json &value)
{
    if (value.is_string()) return value.get<std::string>();
    if (value.is_boolean()) return value.get<bool>() ? "1" : "0";
    if (value.is_number_integer()) return std::to_string(value.get<long long>());
    if (value.is_number_float()) {
        std::ostringstream ss;
        ss << value.get<double>();
        return ss.str();
    }
    throw std::runtime_error("unsupported value type");
}

PartConfigRequest read_part_config_request(const json &body)
{
    PartConfigRequest request;
    if (!body.is_object()) {
        request.error = {{"error", "body_must_be_object"}};
        return request;
    }
    if (!body.contains("part_id") || !body["part_id"].is_number_unsigned()) {
        request.error = {{"error", "missing_part_id"}};
        return request;
    }
    request.part_id  = body["part_id"].get<uint64_t>();
    request.settings = body.value("config", json());
    if (!request.settings.is_object() || request.settings.empty()) request.error = {{"error", "config_must_be_object"}};
    return request;
}

json volume_settings_errors(const json &settings, DynamicPrintConfig &config, const VolumeSettingsRules &rules)
{
    json errors = json::object();
    for (auto it = settings.begin(); it != settings.end(); ++it) {
        const std::string &key = it.key();
        if (key != "extruder" && !PrintRegionConfig::defaults().has(key)) { errors[key] = "not_a_modifier_setting"; continue; }
        if (!rules.allow_sensitive && rules.is_sensitive(key)) { errors[key] = "blocked_by_remote_api_policy"; continue; }
        try {
            config.set_deserialize_strict(key, json_value_to_config_string(it.value()));
            if (key == "extruder") {
                const int extruder = config.opt_int("extruder");
                if (extruder < 0 || extruder > rules.filaments)
                    errors[key] = "out_of_range: 0 (the object's) to " + std::to_string(rules.filaments);
                continue;
            }
            std::string text;
            if (!rules.in_range(key, rules.presets->option(key), *config.option(key), text)) errors[key] = "out_of_range: " + text;
        } catch (const std::exception &e) { errors[key] = e.what(); }
    }
    return errors;
}

PartSettingsChange part_settings_change(const DynamicPrintConfig &own, const json &settings, const VolumeSettingsRules &rules)
{
    DynamicPrintConfig written = own;
    PartSettingsChange change;
    change.errors = volume_settings_errors(settings, written, rules);
    if (change.accepted()) change.config = std::move(written);
    else change.config = own;
    return change;
}

int part_config_volume_index(const ModelObject &mo, uint64_t part_id)
{
    for (size_t i = 0; i < mo.volumes.size(); ++i) {
        const ModelVolume *volume = mo.volumes[i];
        if ((uint64_t) volume->id().id != part_id) continue;
        return volume->is_model_part() || volume->is_modifier() ? int(i) : -1;
    }
    return -1;
}

int part_config_row_volume_index(const ModelObject &mo, const json &target, bool current)
{
    const uint64_t    id    = target.value("volume_id", uint64_t(0));
    const std::string name  = target.value("part", std::string());
    int               found = -1;
    for (size_t i = 0; i < mo.volumes.size(); ++i) {
        const ModelVolume *volume = mo.volumes[i];
        if (current ? (uint64_t) volume->id().id != id : volume->name != name) continue;
        if (current) return int(i);
        if (found >= 0) return -2;
        found = int(i);
    }
    return found;
}

void undo_part_config_row(DynamicPrintConfig &config, const json &target)
{
    const std::string key = target.value("key", std::string());
    if (target.value("had_override", false)) config.set_deserialize_strict(key, target.value("before_raw", std::string()));
    else config.erase(key);
}

PartConfigUndo part_config_undo(const ModelObject &mo, const json &target, bool current)
{
    PartConfigUndo undo;
    const int      index = part_config_row_volume_index(mo, target, current);
    if (index == -2) undo.outcome = PartConfigUndoOutcome::Untracked;
    if (index < 0) return undo;
    DynamicPrintConfig config = mo.volumes[size_t(index)]->config.get();
    try {
        undo_part_config_row(config, target);
    } catch (const std::exception &) {
        undo.outcome = PartConfigUndoOutcome::Unreadable;
        return undo;
    }
    undo.outcome      = PartConfigUndoOutcome::Ready;
    undo.volume_index = index;
    undo.config       = std::move(config);
    return undo;
}

}}} // namespace Slic3r::GUI::RemoteAPI
