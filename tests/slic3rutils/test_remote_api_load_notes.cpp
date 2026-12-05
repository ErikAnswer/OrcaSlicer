#include <catch2/catch_test_macros.hpp>

#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "slic3r/GUI/RemoteAPI/LoadNotes.hpp"
#include "slic3r/GUI/RemoteAPI/UiTaskGate.hpp"

using namespace Slic3r::GUI::RemoteAPI;
using Messages = std::vector<std::string>;

namespace {

UiTaskGate::Post run_posted_now()
{
    return [](UiTaskGate::Task task) { task(); };
}

} // namespace

TEST_CASE("A load the user started shows its dialogs and notes nothing", "[RemoteAPI][LoadNotes]")
{
    UiTaskGate    gate(run_posted_now());
    LoadNoteQueue notes(gate);

    CHECK_FALSE(notes.note_error("C:/models/broken.stl: invalid mesh"));
    CHECK_FALSE(notes.note_warning("C:/models/flat.stl: 1 object(s) with zero volume removed"));

    const LoadNotes taken = notes.take();
    CHECK(taken.errors.empty());
    CHECK(taken.warnings.empty());
}

TEST_CASE("An API load keeps its errors and warnings for the reply instead of showing dialogs", "[RemoteAPI][LoadNotes]")
{
    UiTaskGate    gate(run_posted_now());
    LoadNoteQueue notes(gate);

    gate.arrive([&] {
        CHECK(notes.note_error("C:/models/broken.stl: invalid mesh"));
        CHECK(notes.note_warning("C:/models/flat.stl: 2 object(s) with zero volume removed"));
        CHECK(notes.note_error("C:/models/empty.obj: no geometry"));
        CHECK(notes.note_warning("C:/models/thin.stl: 1 object(s) with zero volume removed"));

        const LoadNotes taken = notes.take();
        CHECK(taken.errors == Messages{"C:/models/broken.stl: invalid mesh", "C:/models/empty.obj: no geometry"});
        CHECK(taken.warnings == Messages{"C:/models/flat.stl: 2 object(s) with zero volume removed",
                                         "C:/models/thin.stl: 1 object(s) with zero volume removed"});
    });
}

TEST_CASE("Once the API task ends the next load shows its dialogs again", "[RemoteAPI][LoadNotes]")
{
    UiTaskGate    gate(run_posted_now());
    LoadNoteQueue notes(gate);

    gate.arrive([&] { notes.note_error("C:/models/broken.stl: invalid mesh"); });

    CHECK_FALSE(notes.note_error("C:/models/other.stl: invalid mesh"));
    CHECK(notes.take().errors == Messages{"C:/models/broken.stl: invalid mesh"});
}

TEST_CASE("A load during an export bracket with no API task shows its dialogs", "[RemoteAPI][LoadNotes]")
{
    UiTaskGate    gate(run_posted_now());
    LoadNoteQueue notes(gate);

    gate.backup(true);
    CHECK_FALSE(notes.note_error("C:/models/broken.stl: invalid mesh"));
    CHECK_FALSE(notes.note_warning("C:/models/flat.stl: 1 object(s) with zero volume removed"));
    gate.backup(false);

    CHECK(notes.take().all().empty());
}

TEST_CASE("Taking the notes empties the queue, so a load never reports an earlier one's", "[RemoteAPI][LoadNotes]")
{
    UiTaskGate    gate(run_posted_now());
    LoadNoteQueue notes(gate);

    gate.arrive([&] {
        notes.note_error("C:/models/first.stl: invalid mesh");
        notes.note_warning("C:/models/first.stl: 1 object(s) with zero volume removed");
    });
    CHECK(notes.take().all().size() == 2);

    gate.arrive([&] {
        notes.note_warning("C:/models/second.stl: 3 object(s) with zero volume removed");
        const LoadNotes second = notes.take();
        CHECK(second.errors.empty());
        CHECK(second.warnings == Messages{"C:/models/second.stl: 3 object(s) with zero volume removed"});
    });
    CHECK(notes.take().all().empty());
}

TEST_CASE("All the notes list the errors before the warnings", "[RemoteAPI][LoadNotes]")
{
    LoadNotes notes;
    notes.warnings = {"C:/models/flat.stl: 1 object(s) with zero volume removed"};
    notes.errors   = {"C:/models/broken.stl: invalid mesh", "C:/models/empty.obj: no geometry"};

    CHECK(notes.all() == Messages{"C:/models/broken.stl: invalid mesh", "C:/models/empty.obj: no geometry",
                                  "C:/models/flat.stl: 1 object(s) with zero volume removed"});
}

TEST_CASE("A note names the file it is about", "[RemoteAPI][LoadNotes]")
{
    CHECK(load_error_note("C:/models/broken.stl", "invalid mesh") == "C:/models/broken.stl: invalid mesh");
    CHECK(zero_volume_note("C:/models/flat.stl", 2) == "C:/models/flat.stl: 2 object(s) with zero volume removed");
}

TEST_CASE("A load's reply carries its warnings only when it dropped something", "[RemoteAPI][LoadNotes]")
{
    const nlohmann::json reply = {{"loaded", true}, {"objects", nlohmann::json::array({{{"name", "templo"}}})}};
    LoadNotes            notes;
    notes.errors.push_back(load_error_note("broken.stl", "invalid mesh"));

    CHECK(with_load_warnings(reply, notes) == reply);

    notes.warnings.push_back(zero_volume_note("templo.step", 1));
    nlohmann::json warned = reply;
    warned["warnings"]    = Messages{zero_volume_note("templo.step", 1)};
    CHECK(with_load_warnings(reply, notes) == warned);
}
