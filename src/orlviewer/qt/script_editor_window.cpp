#include "script_editor_window.hpp"

#if ORL_USE_QT6

#include <utility>

#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QShortcut>
#include <QSplitter>
#include <QTextCursor>
#include <QTextDocumentFragment>
#include <QVBoxLayout>
#include <QWidget>

#include "../python/embedded_python.hpp"

namespace ORL
{

namespace
{

QString utf8(const std::string& value) {
    return QString::fromUtf8(value.data(), static_cast<qsizetype>(value.size()));
}

} // namespace

ScriptEditorWindow::ScriptEditorWindow(
    python::EmbeddedPythonHost& python,
    std::function<void()> refresh_callback,
    QWidget* parent)
    : QMainWindow(parent, Qt::Window),
      python_(python),
      refresh_callback_(std::move(refresh_callback))
{
    setWindowTitle(QStringLiteral("ORL Script Editor"));
    resize(900, 700);

    auto* central = new QWidget(this);
    auto* root_layout = new QVBoxLayout(central);

    auto* script_toolbar = new QHBoxLayout();
    auto* run_button = new QPushButton(QStringLiteral("Run Script"), central);
    auto* run_selection_button =
        new QPushButton(QStringLiteral("Run Selection"), central);
    auto* clear_button = new QPushButton(QStringLiteral("Clear Output"), central);
    run_selection_button->setToolTip(
        QStringLiteral("Run the selected script (Ctrl+Enter)"));
    run_selection_button->setEnabled(false);
    status_label_ = new QLabel(QStringLiteral("Ready"), central);
    script_toolbar->addWidget(run_button);
    script_toolbar->addWidget(run_selection_button);
    script_toolbar->addWidget(clear_button);
    script_toolbar->addStretch();
    script_toolbar->addWidget(status_label_);
    root_layout->addLayout(script_toolbar);

    auto* splitter = new QSplitter(Qt::Vertical, central);
    script_editor_ = new QPlainTextEdit(splitter);
    script_editor_->setPlaceholderText(
        QStringLiteral("Write Python using the current ORL session..."));
    script_editor_->setPlainText(
        QStringLiteral(
            "import orlviewer_live as orl\n"
            "orl.start_live_control()\n"
            "print(orl.live_control_status())\n\n"));

    const auto add_run_selection_shortcut = [this](Qt::Key key) {
        auto* shortcut = new QShortcut(
            QKeySequence(Qt::CTRL | key), script_editor_);
        // Keep Ctrl+Enter local to the script text editor. In particular, it
        // must not become another application-wide viewer shortcut.
        shortcut->setContext(Qt::WidgetWithChildrenShortcut);
        connect(shortcut, &QShortcut::activated,
            this, &ScriptEditorWindow::run_selected_script);
    };
    add_run_selection_shortcut(Qt::Key_Return);
    add_run_selection_shortcut(Qt::Key_Enter);

    connect(script_editor_, &QPlainTextEdit::selectionChanged,
        this, [this, run_selection_button] {
            run_selection_button->setEnabled(
                script_editor_->textCursor().hasSelection());
        });

    output_view_ = new QPlainTextEdit(splitter);
    output_view_->setReadOnly(true);
    output_view_->setPlaceholderText(
        QStringLiteral("Script output and errors appear here."));
    splitter->setStretchFactor(0, 3);
    splitter->setStretchFactor(1, 2);
    root_layout->addWidget(splitter, 1);

    auto* repl_label = new QLabel(QStringLiteral("REPL"), central);
    root_layout->addWidget(repl_label);

    auto* repl_layout = new QHBoxLayout();
    repl_input_ = new QLineEdit(central);
    repl_input_->setPlaceholderText(
        QStringLiteral("Enter a Python expression or statement"));
    auto* repl_button = new QPushButton(QStringLiteral("Run"), central);
    repl_layout->addWidget(repl_input_, 1);
    repl_layout->addWidget(repl_button);
    root_layout->addLayout(repl_layout);

    setCentralWidget(central);

    connect(run_button, &QPushButton::clicked,
        this, &ScriptEditorWindow::run_script);
    connect(run_selection_button, &QPushButton::clicked,
        this, &ScriptEditorWindow::run_selected_script);
    connect(clear_button, &QPushButton::clicked,
        this, &ScriptEditorWindow::clear_output);
    connect(repl_button, &QPushButton::clicked,
        this, &ScriptEditorWindow::run_repl_command);
    connect(repl_input_, &QLineEdit::returnPressed,
        this, &ScriptEditorWindow::run_repl_command);

    // Make the current session immediately available to the REPL. The full
    // script editor still keeps the import visible as a useful starting point.
    std::string error;
    std::string output;
    if (!python_.run_string(
            "import orlviewer_live as orl\n", &error, &output))
    {
        append_output(output, error);
        status_label_->setText(QStringLiteral("Python initialization failed"));
    }
}

void ScriptEditorWindow::show_and_focus() {
    show();
    raise();
    activateWindow();
    script_editor_->setFocus();
}

void ScriptEditorWindow::run_script() {
    const auto script = script_editor_->toPlainText().toUtf8();
    run_source(
        std::string(script.constData(), static_cast<std::size_t>(script.size())),
        "Script");
}

void ScriptEditorWindow::run_selected_script() {
    const auto cursor = script_editor_->textCursor();
    if (!cursor.hasSelection()) {
        status_label_->setText(QStringLiteral("No script selected"));
        return;
    }
    const auto script = cursor.selection().toPlainText().toUtf8();
    run_source(
        std::string(script.constData(), static_cast<std::size_t>(script.size())),
        "Selection");
}

void ScriptEditorWindow::run_source(
    const std::string& source, const char* label)
{
    std::string error;
    std::string output;
    const bool ok = python_.run_string(source, &error, &output);
    append_output(output, error);
    const auto status_prefix = QString::fromUtf8(label);
    status_label_->setText(
        ok ? status_prefix + QStringLiteral(" completed")
           : status_prefix + QStringLiteral(" failed"));
    if (refresh_callback_) {
        refresh_callback_();
    }
}

void ScriptEditorWindow::run_repl_command() {
    const auto command = repl_input_->text().toUtf8();
    if (command.isEmpty()) {
        return;
    }

    const std::string command_text(
        command.constData(), static_cast<std::size_t>(command.size()));
    if (output_view_ != nullptr) {
        output_view_->appendPlainText(QStringLiteral("> ") + utf8(command_text));
    }

    std::string error;
    std::string output;
    const bool ok = python_.run_repl(command_text, &error, &output);
    append_output(output, error);
    status_label_->setText(
        ok ? QStringLiteral("REPL completed")
           : QStringLiteral("REPL failed"));
    repl_input_->clear();
    if (refresh_callback_) {
        refresh_callback_();
    }
}

void ScriptEditorWindow::clear_output() {
    output_view_->clear();
    status_label_->setText(QStringLiteral("Ready"));
}

void ScriptEditorWindow::append_output(
    const std::string& output,
    const std::string& error)
{
    if (!output.empty()) {
        output_view_->appendPlainText(utf8(output));
    }
    if (!error.empty()) {
        output_view_->appendPlainText(
            QStringLiteral("Error: ") + utf8(error));
    }
    output_view_->ensureCursorVisible();
}

} // namespace ORL

#endif
