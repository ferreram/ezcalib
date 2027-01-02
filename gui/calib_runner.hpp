#pragma once

#include <QHash>
#include <QObject>
#include <QProcess>
#include <QStringList>
#include <vector>

// Command to type in a terminal to run the same program
QString commandLine(const QString& _program, const QStringList& _args);

// Runs the calibration with the ezcalib executable, i.e. exactly as from a terminal.
// A new process is used for each calibration, so nothing is shared between two runs.
class CalibRunner : public QObject
{
  Q_OBJECT

public:
  explicit CalibRunner(QObject* _parent = nullptr);
  ~CalibRunner() override;

  static QString     executablePath();
  static QStringList arguments(const QString& _config_path, const QString& _calib_path, const QString& _report_path);

  // _v_images: names of the images of each camera, to follow the progress
  void start(const QStringList& _args, const std::vector<QStringList>& _v_images);
  void cancel();
  bool isRunning() const
  {
    return m_process.state() != QProcess::NotRunning;
  }

  // Explains why an image that was given to the last calibration has no view in its results
  QString missingViewReason(int _cam, const QString& _img) const;

signals:
  void output(const QString& _text);
  void progress(int _nb_done, int _nb_images, const QString& _step);
  void finished(bool _success, const QString& _error);

private:
  void readOutput();
  void parseLine(const QString& _line);

  QProcess                 m_process;
  QByteArray               m_pending;
  QString                  m_last_error;
  bool                     m_cancelled = false;
  std::vector<QStringList> m_v_images;

  int     m_cam = 0;
  QString m_img;

  // For each camera, whether the target was detected in the processed images
  std::vector<QHash<QString, bool>> m_v_detected;

  // For each camera, images that were rejected because of their blur
  std::vector<QStringList> m_v_blurry;
};
