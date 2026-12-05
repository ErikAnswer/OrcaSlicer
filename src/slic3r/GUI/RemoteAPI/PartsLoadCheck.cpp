#include "PartsLoadCheck.hpp"

#include <algorithm>
#include <utility>

namespace Slic3r { namespace GUI { namespace RemoteAPI {

namespace {

std::string with_forward_slashes(std::string path, PathSeparators separators)
{
    if (separators == PathSeparators::ForwardAndBack)
        std::replace(path.begin(), path.end(), '\\', '/');
    return path;
}

} // namespace

bool same_file(const std::string &lhs, const std::string &rhs, PathSeparators separators)
{
    return with_forward_slashes(lhs, separators) == with_forward_slashes(rhs, separators);
}

std::vector<std::string> files_without_parts(const std::vector<std::string> &files, const std::vector<std::string> &part_sources,
                                             PathSeparators separators)
{
    std::vector<std::string> missing;
    for (const std::string &file : files) {
        const bool gave_a_part = std::any_of(part_sources.begin(), part_sources.end(),
                                             [&file, separators](const std::string &source) { return same_file(file, source, separators); });
        if (!gave_a_part)
            missing.push_back(file);
    }
    return missing;
}

nlohmann::json parts_load_refusal(const PartsLoad &load)
{
    const std::vector<std::string> missing = files_without_parts(load.files, load.part_sources, load.separators);
    if (load.objects == 1 && missing.empty() && load.notes.errors.empty())
        return nullptr;
    nlohmann::json refusal = {{"error", "load_failed"}};
    if (!missing.empty())
        refusal["files_without_parts"] = missing;
    if (load.objects > 0) {
        refusal["files"]      = load.files.size();
        refusal["parts_read"] = load.part_sources.size();
        refusal["detail"]     = "not every file could be read as a part; nothing was added";
    }
    if (const std::vector<std::string> messages = load.notes.all(); !messages.empty())
        refusal["errors"] = messages;
    return refusal;
}

nlohmann::json parts_load_reply(nlohmann::json objects, const LoadNotes &notes)
{
    const bool     single_object = objects.size() == 1;
    nlohmann::json reply         = {{"loaded", true}, {"single_object", single_object}, {"objects", std::move(objects)}};
    if (!notes.warnings.empty())
        reply["warnings"] = notes.warnings;
    return reply;
}

}}} // namespace Slic3r::GUI::RemoteAPI
