#include <QApplication>
#include <QMessageBox>

#include "main_window.hpp"

// Usage: ezcalib_gui (optional: config.yaml or report.json)
int
main(int argc, char* argv[])
{
  QApplication app(argc, argv);

  MainWindow window;
  window.show();

  const QStringList args = QApplication::arguments();
  if (args.size() > 1)
  {
    try
    {
      if (args[1].endsWith(".json"))
        window.openReport(args[1]);
      else
        window.openConfig(args[1]);
    }
    catch (const std::exception& e)
    {
      QMessageBox::warning(&window, "EZCalib", QString::fromStdString(e.what()));
    }
  }

  return QApplication::exec();
}
