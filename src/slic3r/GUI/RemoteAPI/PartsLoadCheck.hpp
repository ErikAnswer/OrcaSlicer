#pragma once
// Whether a {"parts": [...]} load is the model the request asked for, and the reply it gets. Plater::load_files skips
// a file it cannot read and drops an object with zero volume, so a file can end up without a part while the solids of
// another file make up the count: each part is matched to the file it came from. No GUI, so the tests read it as it is.
#include <cstddef>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "LoadNotes.hpp"

namespace Slic3r { namespace GUI { namespace RemoteAPI {

// Plater::load_files turns '/' into '\' on Windows before reading a file, so there both separators name the same file;
// elsewhere '\' is part of a file name.
enum class PathSeparators { ForwardOnly, ForwardAndBack };
#ifdef _WIN32
constexpr PathSeparators HOST_PATH_SEPARATORS = PathSeparators::ForwardAndBack;
#else
constexpr PathSeparators HOST_PATH_SEPARATORS = PathSeparators::ForwardOnly;
#endif

struct PartsLoad
{
    std::vector<std::string> requested;    // what the request named for each file: its path or library URL
    std::vector<std::string> files;        // the file read for each entry: its path, or where its URL was downloaded
    std::vector<std::string> part_sources; // the file each loaded part came from (ModelVolume::source.input_file)
    size_t                   objects = 0;  // the objects the load added to the plate
    LoadNotes                notes;
    PathSeparators           separators = HOST_PATH_SEPARATORS;
};

bool same_file(const std::string &lhs, const std::string &rhs, PathSeparators separators);
// The positions of the files that gave no part, in the order of the request.
std::vector<size_t> files_without_parts(const std::vector<std::string> &files, const std::vector<std::string> &part_sources,
                                        PathSeparators separators);

// Null when the load is one object with a part from every file and nothing unread; otherwise the 422 load_failed
// reply, naming in files_without_parts what the request asked for, and nothing the load added may stay on the plate.
nlohmann::json parts_load_refusal(const PartsLoad &load);
// The 200 reply, with the warnings of what the load dropped.
nlohmann::json parts_load_reply(nlohmann::json objects, const LoadNotes &notes);

}}} // namespace Slic3r::GUI::RemoteAPI
