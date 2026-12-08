// gtkmm 4 front end. The Java GUI (app.freerouting.gui) is not ported yet: this is the placeholder
// application that the build installs when the GUI is enabled (CMake FREEROUTING_BUILD_GUI, Gentoo
// USE=gui). It only checks that the toolkit and the router library link together and points the
// user to the command line router.

#include "freerouting/settings/RouterSettings.hpp"

#include <gtkmm.h>

namespace {

class MainWindow : public Gtk::ApplicationWindow {
 public:
  MainWindow() {
    set_title("Freerouting");
    set_default_size(520, 200);

    box_.set_margin(24);
    box_.set_spacing(12);

    title_.set_markup("<b>Freerouting (C++ port)</b>");
    message_.set_text(
        "The graphical interface is not ported yet.\n"
        "Use the command line router:\n\n"
        "    freerouting_cli -de design.dsn -do design.ses");
    message_.set_selectable(true);
    message_.set_wrap(true);
    message_.set_halign(Gtk::Align::START);

    quit_.set_label("Close");
    quit_.set_halign(Gtk::Align::END);
    quit_.signal_clicked().connect([this] { close(); });

    box_.append(title_);
    box_.append(message_);
    box_.append(quit_);
    set_child(box_);
  }

 private:
  Gtk::Box box_{Gtk::Orientation::VERTICAL};
  Gtk::Label title_;
  Gtk::Label message_;
  Gtk::Button quit_;
};

}  // namespace

int main(int argc, char** argv) {
  // Touch the router library so the GUI build links against it like the real front end will.
  freerouting::settings::RouterSettings defaults;
  (void)defaults;

  auto app = Gtk::Application::create("app.freerouting.cpp");
  return app->make_window_and_run<MainWindow>(argc, argv);
}
