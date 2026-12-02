#include <catch2/catch_test_macros.hpp>

#include <string>
#include <vector>

#include "slic3r/GUI/RemoteAPI/ModelLoadRequest.hpp"

using namespace Slic3r::GUI::RemoteAPI;
using json = nlohmann::json;

namespace {

const std::string LIBRARY = "http://impresora3d.casa/api/download?root=out&path=";

json many_files(size_t count)
{
    json files = json::array();
    for (size_t i = 0; i < count; ++i)
        files.push_back("C:/models/" + std::to_string(i) + ".stl");
    return files;
}

} // namespace

TEST_CASE("Two or more mesh or STEP files are loaded as a part each", "[RemoteAPI][parts]")
{
    const ModelPartsRequest request = read_model_parts_request(json::array({LIBRARY + "templo/body.stl", "C:/models/gold.STL",
                                                                           "C:/models/gems.step"}));
    REQUIRE(request.accepted());
    REQUIRE(request.sources.size() == 3);
    CHECK(request.sources[0].url == LIBRARY + "templo/body.stl");
    CHECK(request.sources[0].path == "body.stl");
    CHECK(request.sources[1].url.empty());
    CHECK(request.sources[1].path == "C:/models/gold.STL");
    CHECK_FALSE(request.splits_solids());
}

TEST_CASE("A single STEP file is loaded with a part per solid", "[RemoteAPI][parts]")
{
    const std::vector<std::string> entries = {"C:/models/templo.step", "C:/models/TEMPLO.STP", LIBRARY + "templo/solids.step"};
    for (const std::string &entry : entries) {
        CAPTURE(entry);
        const ModelPartsRequest request = read_model_parts_request(json::array({entry}));
        REQUIRE(request.accepted());
        CHECK(request.sources.size() == 1);
        CHECK(request.splits_solids());
    }
}

TEST_CASE("A single mesh file is not a parts request", "[RemoteAPI][parts]")
{
    const std::vector<std::string> entries = {"C:/models/body.stl", "C:/models/body.obj", LIBRARY + "templo/body.stl"};
    for (const std::string &entry : entries) {
        CAPTURE(entry);
        const ModelPartsRequest request = read_model_parts_request(json::array({entry}));
        CHECK_FALSE(request.accepted());
        CHECK_FALSE(request.splits_solids());
        CHECK(request.status == 400);
        CHECK(request.error["error"] == "bad_parts");
        CHECK(request.error["part"] == entry);
        CHECK(request.sources.empty());
    }
}

TEST_CASE("A parts list out of shape is refused before any file is read", "[RemoteAPI][parts]")
{
    for (const json &parts : {json::array(), json("C:/models/body.stl"), json::object({{"path", "C:/models/body.stl"}}),
                              json::array({json("C:/models/body.stl"), json(3)}), many_files(MODEL_PARTS_LIMIT + 1)}) {
        CAPTURE(parts.dump());
        const ModelPartsRequest request = read_model_parts_request(parts);
        CHECK(request.status == 400);
        CHECK(request.error["error"] == "bad_parts");
    }
    CHECK(read_model_parts_request(many_files(MODEL_PARTS_LIMIT)).accepted());
}

TEST_CASE("Parts by URL only come from the home model library", "[RemoteAPI][parts]")
{
    const std::vector<std::string> urls = {"http://example.com/body.stl", "http://user@impresora3d.casa/body.stl",
                                           "https://impresora3d.casa.example.com/body.stl"};
    for (const std::string &url : urls) {
        CAPTURE(url);
        const ModelPartsRequest request = read_model_parts_request(json::array({"C:/models/gold.stl", url}));
        CHECK(request.status == 403);
        CHECK(request.error["error"] == "url_not_allowed");
        CHECK(request.error["part"] == url);
    }
    CHECK(read_model_parts_request(json::array({"HTTPS://Impresora3D.casa:8443/models/body.stl", "http://192.168.1.17/gold.stl"}))
              .accepted());
}

TEST_CASE("Parts are plain meshes or STEP, never a project", "[RemoteAPI][parts]")
{
    const std::vector<std::string> entries = {"C:/models/gold.3mf", LIBRARY + "templo/gold.3mf", "C:/models/gold.stl.zip"};
    for (const std::string &entry : entries) {
        CAPTURE(entry);
        const ModelPartsRequest request = read_model_parts_request(json::array({"C:/models/body.stl", entry}));
        CHECK(request.status == 422);
        CHECK(request.error["error"] == "unsupported_format");
        CHECK(request.error["part"] == entry);
    }
}

TEST_CASE("A library URL names the file after its path parameter", "[RemoteAPI][parts]")
{
    CHECK(model_filename_from_url(LIBRARY + "templo/sub/gold%20inlay.stl") == "gold inlay.stl");
    CHECK(model_filename_from_url("http://impresora3d.casa/models/body.STL#top") == "body.STL");
    CHECK(model_filename_from_url("http://impresora3d.casa/models/a%3Fb.stl") == "a_b.stl");
    CHECK(model_filename_from_url("http://impresora3d.casa") == "");
    CHECK(is_step_filename("templo.Step"));
    CHECK_FALSE(is_step_filename("templo.step.stl"));
}
