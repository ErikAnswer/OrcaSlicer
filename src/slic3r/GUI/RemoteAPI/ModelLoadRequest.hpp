#pragma once
// What POST /api/v1/model takes before anything reaches the plate: library URLs from the home model library only,
// plain meshes and STEP only (a .3mf carries print settings such as post_process and *_gcode, and stays a local,
// human choice), and the shape of a {"parts": [...]} request. No GUI, so the tests read it as it is.
#include <cstddef>
#include <set>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

namespace Slic3r { namespace GUI { namespace RemoteAPI {

extern const std::set<std::string> MODEL_URL_HOSTS;
constexpr size_t                    MODEL_PARTS_LIMIT = 32;

std::string to_lower_ascii(std::string text);
std::string model_url_host(const std::string &url);
bool        is_model_library_url(const std::string &url);
bool        is_model_url_extension(const std::string &filename);
bool        is_step_filename(const std::string &filename);
// The last path segment, or, for download endpoints such as the library's /api/download?root=out&path=<file>, the
// base name of the "path" parameter; characters Windows refuses in a file name become '_'.
std::string model_filename_from_url(const std::string &url);

struct ModelPartSource
{
    std::string path; // the file on this machine, or the file name a library URL downloads to
    std::string url;  // empty for a file on this machine
};

// {"parts": [...]}: 2 to MODEL_PARTS_LIMIT files, one part each, or a single STEP file, one part per solid.
struct ModelPartsRequest
{
    std::vector<ModelPartSource> sources;
    int                          status = 200;
    nlohmann::json               error;

    bool accepted() const { return error.is_null(); }
    bool splits_solids() const { return accepted() && sources.size() == 1; }
};

ModelPartsRequest read_model_parts_request(const nlohmann::json &parts);

}}} // namespace Slic3r::GUI::RemoteAPI
