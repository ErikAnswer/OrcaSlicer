#include "ModelLoadRequest.hpp"

#include "slic3r/Utils/Http.hpp"

#include <algorithm>
#include <cctype>
#include <sstream>

#include <boost/algorithm/string/predicate.hpp>

namespace Slic3r { namespace GUI { namespace RemoteAPI {

const std::set<std::string> MODEL_URL_HOSTS = {"impresora3d.casa", "192.168.1.17", "impresora3d.tail5f3ef6.ts.net"};

namespace {

const std::vector<std::string> MODEL_URL_EXTENSIONS = {".stl", ".obj", ".step", ".stp"};

std::string basename_of(const std::string &path)
{
    const size_t slash = path.find_last_of("/\\");
    return slash == std::string::npos ? path : path.substr(slash + 1);
}

nlohmann::json bad_parts(const char *detail) { return {{"error", "bad_parts"}, {"detail", detail}}; }

} // namespace

std::string to_lower_ascii(std::string text)
{
    std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) { return (char) std::tolower(c); });
    return text;
}

std::string model_url_host(const std::string &url)
{
    const size_t start = url.find("://");
    if (start == std::string::npos)
        return {};
    const size_t      end       = url.find_first_of("/?#", start + 3);
    const std::string authority = url.substr(start + 3, end == std::string::npos ? std::string::npos : end - (start + 3));
    if (authority.find('@') != std::string::npos)
        return {};
    return to_lower_ascii(authority.substr(0, authority.find(':')));
}

bool is_model_library_url(const std::string &url) { return MODEL_URL_HOSTS.count(model_url_host(url)) != 0; }

bool is_model_url_extension(const std::string &filename)
{
    const std::string lower = to_lower_ascii(filename);
    return std::any_of(MODEL_URL_EXTENSIONS.begin(), MODEL_URL_EXTENSIONS.end(),
                       [&lower](const std::string &ext) { return boost::ends_with(lower, ext); });
}

bool is_step_filename(const std::string &filename)
{
    const std::string lower = to_lower_ascii(filename);
    return boost::ends_with(lower, ".step") || boost::ends_with(lower, ".stp");
}

std::string model_filename_from_url(const std::string &url)
{
    const size_t      fragment      = url.find('#');
    const std::string without_frag  = url.substr(0, fragment);
    const size_t      query_start   = without_frag.find('?');
    const std::string without_query = without_frag.substr(0, query_start);
    const size_t      host_start    = without_query.find("://");
    if (host_start == std::string::npos || without_query.find('/', host_start + 3) == std::string::npos)
        return {};

    std::string name = Http::url_decode(basename_of(without_query));
    if (!is_model_url_extension(name) && query_start != std::string::npos) {
        std::istringstream query(without_frag.substr(query_start + 1));
        std::string        param;
        while (std::getline(query, param, '&'))
            if (boost::starts_with(param, "path="))
                name = basename_of(Http::url_decode(param.substr(5)));
    }
    for (char &c : name)
        if (static_cast<unsigned char>(c) < 0x20 || std::string("<>:\"/\\|?*").find(c) != std::string::npos)
            c = '_';
    return name;
}

ModelPartsRequest read_model_parts_request(const nlohmann::json &parts)
{
    ModelPartsRequest request;
    auto refuse = [&request](int status, nlohmann::json error) {
        request.sources.clear();
        request.status = status;
        request.error  = std::move(error);
        return request;
    };
    if (!parts.is_array() || parts.empty() || parts.size() > MODEL_PARTS_LIMIT ||
        !std::all_of(parts.begin(), parts.end(), [](const nlohmann::json &v) { return v.is_string(); }))
        return refuse(400, bad_parts("parts: 2 to 32 file paths or library URLs, or a single STEP file"));

    for (const nlohmann::json &entry : parts) {
        ModelPartSource source{entry.get<std::string>(), std::string()};
        if (boost::istarts_with(source.path, "http://") || boost::istarts_with(source.path, "https://")) {
            source.url = source.path;
            if (!is_model_library_url(source.url))
                return refuse(403, {{"error", "url_not_allowed"}, {"part", source.url},
                                    {"detail", "URL loads only accept the home model library"}});
            source.path = model_filename_from_url(source.url);
        }
        if (!is_model_url_extension(source.path))
            return refuse(422, {{"error", "unsupported_format"}, {"part", entry},
                                {"detail", "parts support .stl, .obj, .step, .stp"}});
        request.sources.push_back(std::move(source));
    }

    if (request.sources.size() == 1 && !is_step_filename(request.sources.front().path)) {
        nlohmann::json error = bad_parts("a single file in parts must be a STEP file, loaded with a part per solid; "
                                         "load any other single file with path or url");
        error["part"] = parts.front();
        return refuse(400, std::move(error));
    }
    return request;
}

}}} // namespace Slic3r::GUI::RemoteAPI
