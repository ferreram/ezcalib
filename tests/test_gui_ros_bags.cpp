// Extracts the images of ROS bags from the GUI.
// Usage: test_gui_ros_bags uv make_test_bags.py (optional: folder for a screenshot)

#include <QApplication>
#include <QDir>
#include <QDoubleSpinBox>
#include <QEventLoop>
#include <QLineEdit>
#include <QPixmap>
#include <QProcess>
#include <QPushButton>
#include <QTemporaryDir>
#include <QTimer>
#include <QTreeWidget>
#include <iostream>

#include "calib_config.hpp"
#include "config_panel.hpp"
#include "main_window.hpp"
#include "ros_bag_dialog.hpp"

static int nb_failures = 0;

static void
check(const bool _ok, const std::string& _what)
{
  std::cerr << (_ok ? "[ OK ] " : "[FAIL] ") << _what << "\n";
  nb_failures += !_ok;
}

static bool
waitForScript(RosBagDialog& _dialog)
{
  bool       success = false;
  QEventLoop loop;
  QObject::connect(&_dialog, &RosBagDialog::scriptFinished, &loop, [&](const bool _success) {
    success = _success;
    loop.quit();
  });
  QTimer::singleShot(120000, &loop, &QEventLoop::quit);
  if (_dialog.isRunning())
    loop.exec();
  return success;
}

static QPushButton*
button(const QWidget& _widget, const QString& _text)
{
  for (auto* candidate : _widget.findChildren<QPushButton*>())
    if (candidate->text() == _text)
      return candidate;
  throw std::runtime_error("no button: " + _text.toStdString());
}

static void
testStereo(const QString& _bag, const QString& _screenshots)
{
  const std::string name = QFileInfo(_bag).fileName().toStdString();

  MainWindow window;
  window.show();
  auto& dialog = *window.rosBagDialog();
  dialog.open();
  auto& panel  = *window.findChild<ConfigPanel*>();
  auto* topics = dialog.findChild<QTreeWidget*>();
  auto* use    = button(dialog, "Use these images for the calibration");

  // The parameters must be kept
  CalibConfig config             = panel.config();
  config.v_cameras[0].dist_model = "kannalabrandt";
  config.square_size             = 0.123;
  panel.setConfig(config);

  dialog.setBags({_bag});
  check(waitForScript(dialog) && topics->topLevelItemCount() == 2 && topics->topLevelItem(0)->text(0) == "/left"
            && topics->topLevelItem(1)->text(0) == "/right/compressed" && topics->topLevelItem(1)->text(3) == "20",
        name + ": the image topics are listed");
  check(!dialog.startExtraction(false).isEmpty(), name + ": a topic must be selected");

  // Right camera first
  topics->topLevelItem(0)->setCheckState(0, Qt::Checked);
  topics->topLevelItem(1)->setCheckState(0, Qt::Checked);
  topics->setCurrentItem(topics->topLevelItem(1));
  button(dialog, "Move up")->click();
  check(topics->topLevelItem(0)->text(0) == "/right/compressed" && topics->topLevelItem(0)->text(1) == "Camera 0"
            && topics->topLevelItem(1)->text(1) == "Camera 1",
        name + ": the topics are reordered");

  const QString output = dialog.findChild<QLineEdit*>("output")->text();
  auto*         rate   = dialog.findChild<QDoubleSpinBox*>("rate");
  rate->setValue(0.);
  check(dialog.startExtraction(false).isEmpty() && waitForScript(dialog), name + ": the images are extracted");
  const QStringList right = listImages(output + "/cam0");
  check(right.size() == 20 && listImages(output + "/cam1").size() == 20 && !right.contains(listImages(output + "/cam1")[0]),
        name + ": the cameras are not synchronized with the default tolerance");

  check(dialog.startExtraction(false).isEmpty() && !waitForScript(dialog) && !use->isEnabled()
            && listImages(output + "/cam0").size() == 20,
        name + ": the previous images are not replaced by default");

  dialog.findChild<QDoubleSpinBox*>("tolerance")->setValue(3.);
  rate->setValue(10.);
  check(dialog.startExtraction(true).isEmpty() && waitForScript(dialog), name + ": the previous images are replaced");
  check(listImages(output + "/cam0").size() == 10 && listImages(output + "/cam0") == listImages(output + "/cam1"),
        name + ": the cameras are synchronized with a larger tolerance");
  if (!_screenshots.isEmpty())
    check(dialog.grab().save(_screenshots + "/ros_bags.png"), "screenshot");

  check(use->isEnabled(), name + ": the images can be used");
  use->click();
  const CalibConfig res = panel.config();
  check(!dialog.isVisible() && res.v_cameras.size() == 2 && res.v_cameras[0].images_folder == output + "/cam0"
            && res.v_cameras[1].images_folder == output + "/cam1" && res.v_cameras[1].dist_model == "kannalabrandt"
            && res.square_size == 0.123,
        name + ": the folders of the cameras are set, and the other parameters are kept");
  QApplication::processEvents();
  if (!_screenshots.isEmpty())
    check(window.grab().save(_screenshots + "/ros_bags_main.png"), "screenshot");
}

static void
testCancel(const QString& _bag)
{
  RosBagDialog dialog;
  dialog.setBags({_bag});
  waitForScript(dialog);
  dialog.findChild<QDoubleSpinBox*>("rate")->setValue(0.);
  const QString folder = dialog.findChild<QLineEdit*>("output")->text() + "/cam0";
  // The only topic is already selected
  check(dialog.startExtraction(false).isEmpty(), "cancel: the extraction starts");

  QTimer timer;
  bool   has_images = false;
  QObject::connect(&timer, &QTimer::timeout, &dialog, [&] {
    if (!has_images && !listImages(folder).isEmpty())
    {
      has_images = true;
      dialog.cancel();
    }
  });
  timer.start(5);
  check(!waitForScript(dialog) && has_images && QDir(folder).exists() && listImages(folder).isEmpty(),
        "cancel: the incomplete set of images is removed");
}

int
main(int argc, char* argv[])
{
  QApplication  app(argc, argv);
  QTemporaryDir dir;
  try
  {
    if (argc < 3)
      throw std::runtime_error("missing arguments");
    QProcess process;
    process.setProcessChannelMode(QProcess::ForwardedChannels);
    process.start(argv[1], {"run", "--script", argv[2], dir.path()});
    if (!process.waitForFinished(300000) || process.exitCode() != 0)
      throw std::runtime_error("the bags can not be created");

    const QString screenshots = argc > 3 ? argv[3] : "";
    testStereo(dir.filePath("stereo.bag"), screenshots);
    testStereo(dir.filePath("stereo_ros2"), {});
    testCancel(dir.filePath("long.bag"));

    RosBagDialog dialog;
    dialog.setBags({dir.filePath("stereo.bag"), dir.filePath("stereo_ros2")});
    check(!dialog.isRunning(), "ROS1 and ROS2 bags are not mixed");
    dialog.setBags({dir.filePath("missing.bag")});
    check(!waitForScript(dialog), "a missing bag is reported");
  }
  catch (const std::exception& e)
  {
    check(false, std::string("unexpected exception: ") + e.what());
  }
  std::cerr << "\n" << nb_failures << " failure(s)\n";
  return nb_failures == 0 ? 0 : 1;
}
