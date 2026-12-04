#pragma once
// What Plater::load_files could not read (errors) or dropped from what it read (warnings) during a Remote API load:
// with no one to click OK, the reply carries them in place of the dialogs. No GUI, so the tests read it as it is.
#include <functional>
#include <string>
#include <vector>

namespace Slic3r { namespace GUI { namespace RemoteAPI {

struct LoadNotes
{
    std::vector<std::string> errors;
    std::vector<std::string> warnings;

    // The errors, then the warnings, each in the order they were noted.
    std::vector<std::string> all() const;
};

// One API load's notes. GUI thread only.
class LoadNoteQueue
{
public:
    // api_load_running: an API task is on the stack, so a dialog would have no one to answer it.
    explicit LoadNoteQueue(std::function<bool()> api_load_running);

    // true: the API load keeps the message for its reply; false: no API load runs and the caller shows its dialog.
    bool note_error(const std::string &message);
    bool note_warning(const std::string &message);
    // What was noted since the last take, leaving the queue empty for the next load.
    LoadNotes take();

private:
    std::function<bool()> m_api_load_running;
    LoadNotes             m_notes;
};

std::string load_error_note(const std::string &filename, const std::string &reason);
std::string zero_volume_note(const std::string &filename, int removed_objects);

}}} // namespace Slic3r::GUI::RemoteAPI
