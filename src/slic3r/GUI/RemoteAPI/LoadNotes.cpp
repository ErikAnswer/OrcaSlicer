#include "LoadNotes.hpp"

#include <utility>

namespace Slic3r { namespace GUI { namespace RemoteAPI {

std::vector<std::string> LoadNotes::all() const
{
    std::vector<std::string> messages = errors;
    messages.insert(messages.end(), warnings.begin(), warnings.end());
    return messages;
}

LoadNoteQueue::LoadNoteQueue(const UiTaskGate &gate) : m_gate(gate) {}

bool LoadNoteQueue::note_error(const std::string &message)
{
    if (!m_gate.task_active())
        return false;
    m_notes.errors.push_back(message);
    return true;
}

bool LoadNoteQueue::note_warning(const std::string &message)
{
    if (!m_gate.task_active())
        return false;
    m_notes.warnings.push_back(message);
    return true;
}

LoadNotes LoadNoteQueue::take() { return std::exchange(m_notes, {}); }

std::string load_error_note(const std::string &filename, const std::string &reason) { return filename + ": " + reason; }

std::string zero_volume_note(const std::string &filename, int removed_objects)
{
    return filename + ": " + std::to_string(removed_objects) + " object(s) with zero volume removed";
}

nlohmann::json with_load_warnings(nlohmann::json reply, const LoadNotes &notes)
{
    if (!notes.warnings.empty())
        reply["warnings"] = notes.warnings;
    return reply;
}

}}} // namespace Slic3r::GUI::RemoteAPI
