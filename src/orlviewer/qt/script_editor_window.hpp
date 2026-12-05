#pragma once

#if ORL_USE_QT6

#include <functional>
#include <string>

#include <QMainWindow>

class QLabel;
class QLineEdit;
class QPlainTextEdit;

namespace ORL::python
{
class EmbeddedPythonHost;
}

namespace ORL
{

class ScriptEditorWindow final : public QMainWindow {
public:
    ScriptEditorWindow(
        python::EmbeddedPythonHost& python,
        std::function<void()> refresh_callback,
        QWidget* parent = nullptr);

    void show_and_focus();

private:
    void run_script();
    void run_selected_script();
    void run_source(const std::string& source, const char* label);
    void run_repl_command();
    void clear_output();
    void append_output(
        const std::string& output,
        const std::string& error);

    python::EmbeddedPythonHost& python_;
    std::function<void()> refresh_callback_;
    QPlainTextEdit* script_editor_ = nullptr;
    QPlainTextEdit* output_view_ = nullptr;
    QLineEdit* repl_input_ = nullptr;
    QLabel* status_label_ = nullptr;
};

} // namespace ORL

#endif
