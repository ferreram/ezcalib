#include "calib_runner.hpp"

#include <QCoreApplication>
#include <QDir>
#include <QFileInfo>
#include <algorithm>

#include "calib_report.hpp"

namespace
{

QString
shellQuoted(QString _arg)
{
  return "'" + _arg.replace("'", "'\\''") + "'";
}

}  // namespace

QString
commandLine(const QString& _program, const QStringList& _args)
{
  QString command = shellQuoted(_program);
  for (const auto& arg : _args)
  {
    command += " " + shellQuoted(arg);
  }
  return command;
}

CalibRunner::CalibRunner(QObject* _parent)
    : QObject(_parent)
{
  m_process.setProcessChannelMode(QProcess::MergedChannels);

  connect(&m_process, &QProcess::readyReadStandardOutput, this, &CalibRunner::readOutput);

  connect(&m_process, &QProcess::errorOccurred, this, [this](QProcess::ProcessError _error) {
    // The other errors are followed by the finished() signal of the process
    if (_error == QProcess::FailedToStart)
    {
      emit finished(false, "Failed to start " + m_process.program() + ": " + m_process.errorString());
    }
  });

  connect(&m_process,
          static_cast<void (QProcess::*)(int, QProcess::ExitStatus)>(&QProcess::finished),
          this,
          [this](int _code, QProcess::ExitStatus _status) {
            readOutput();
            if (!m_pending.isEmpty())
            {
              parseLine(QString::fromUtf8(m_pending));
              m_pending.clear();
            }

            if (m_cancelled)
              emit finished(false, "Calibration cancelled.");
            else if (_status == QProcess::CrashExit)
              emit finished(false, "The calibration crashed: see the log.");
            else if (_code != 0 && _code != kIncompleteExitCode)
              emit finished(false, m_last_error.isEmpty() ? "The calibration failed: see the log." : m_last_error);
            else
              emit finished(true, {});
          });
}

CalibRunner::~CalibRunner()
{
  m_process.disconnect(this);
  if (isRunning())
  {
    m_process.kill();
    m_process.waitForFinished(2000);
  }
}

QString
CalibRunner::executablePath()
{
  return QDir(QCoreApplication::applicationDirPath()).filePath("ezcalib");
}

QStringList
CalibRunner::arguments(const QString& _config_path, const QString& _calib_path, const QString& _report_path)
{
  return {_config_path, _calib_path, "--report", _report_path};
}

void
CalibRunner::start(const QStringList& _args, const std::vector<QStringList>& _v_images)
{
  m_pending.clear();
  m_last_error.clear();
  m_img.clear();
  m_cancelled = false;
  m_cam       = 0;
  m_v_images  = _v_images;
  m_v_detected.assign(_v_images.size(), {});
  m_v_blurry.assign(_v_images.size(), {});

  m_process.start(executablePath(), _args);
}

void
CalibRunner::cancel()
{
  m_cancelled = true;
  m_process.kill();
}

QString
CalibRunner::missingViewReason(const int _cam, const QString& _img) const
{
  if (_cam >= static_cast<int>(m_v_detected.size()))
  {
    return "Not used";
  }
  const auto it = m_v_detected[_cam].find(_img);
  if (it == m_v_detected[_cam].end())
  {
    return "Skipped";
  }
  if (m_v_blurry[_cam].contains(_img))
  {
    return "Too blurry";
  }
  return *it ? "No pose found" : "No target found";
}

void
CalibRunner::readOutput()
{
  const QByteArray data = m_process.readAllStandardOutput();
  if (data.isEmpty())
  {
    return;
  }

  m_pending += data;
  const int end = static_cast<int>(m_pending.lastIndexOf('\n'));
  if (end < 0)
  {
    return;
  }

  const QString text = QString::fromUtf8(m_pending.left(end));
  m_pending.remove(0, end + 1);

  emit output(text);
  for (const auto& line : text.split('\n'))
  {
    parseLine(line);
  }
}

void
CalibRunner::parseLine(const QString& _line)
{
  static const QString kCamera   = "Calibrating camera #";
  static const QString kAddImage = "Adding image : ";
  static const QString kBlurry   = "Too blurry: ";

  const int nb_cams = static_cast<int>(m_v_images.size());

  int nb_images = 0, nb_previous = 0;
  for (int i = 0; i < nb_cams; ++i)
  {
    nb_previous += i < m_cam ? static_cast<int>(m_v_images[i].size()) : 0;
    nb_images += static_cast<int>(m_v_images[i].size());
  }

  if (_line.startsWith(kCamera))
  {
    m_cam = std::max(0, std::min(_line.mid(kCamera.size()).toInt(), nb_cams - 1));
  }
  else if (_line.startsWith(kAddImage))
  {
    m_img = QFileInfo(_line.mid(kAddImage.size())).fileName();
    m_v_detected[m_cam].insert(m_img, true);

    const int idx = static_cast<int>(m_v_images[m_cam].indexOf(m_img));
    emit progress(nb_previous + idx, nb_images, QString("Camera %1: detecting the target in %2").arg(m_cam).arg(m_img));
  }
  else if (_line.startsWith("No target detected!"))
  {
    m_v_detected[m_cam].insert(m_img, false);
  }
  else if (_line.startsWith(kBlurry))
  {
    // Followed by the blur, in parentheses
    m_v_blurry[m_cam] << _line.mid(kBlurry.size(), _line.lastIndexOf(" (") - kBlurry.size());
  }
  else if (_line.contains("Ceres based Calibration Optimization"))
  {
    emit progress(nb_previous + static_cast<int>(m_v_images[m_cam].size()),
                  nb_images,
                  QString("Camera %1: optimizing the calibration").arg(m_cam));
  }
  else if (_line.startsWith("Multi-Camera Calib"))
  {
    emit progress(nb_images, nb_images, "Optimizing the transformations between the cameras");
  }
  else if (_line.startsWith("ERROR! "))
  {
    m_last_error = _line.mid(7);
  }
}
