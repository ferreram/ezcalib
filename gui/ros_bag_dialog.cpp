#include "ros_bag_dialog.hpp"

#include <QCheckBox>
#include <QCoreApplication>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFontDatabase>
#include <QFormLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QProcessEnvironment>
#include <QProgressBar>
#include <QPushButton>
#include <QRegularExpression>
#include <QSignalBlocker>
#include <QStandardPaths>
#include <QTreeWidget>
#include <QVBoxLayout>

#include "calib_runner.hpp"

namespace
{

enum Column
{
  kColTopic,
  kColCamera,
  kColType,
  kColMessages
};

bool
isRos1Bag(const QString& _path)
{
  return _path.endsWith(".bag") && QFileInfo(_path).isFile();
}

QString
scriptPath(const QString& _name)
{
  // Installed program, or else program run from its build folder
  const QString installed
      = QDir(QCoreApplication::applicationDirPath()).absoluteFilePath("../share/ezcalib/scripts/" + _name);
  return QDir::cleanPath(QFileInfo::exists(installed) ? installed : EZCALIB_SCRIPTS_DIR "/" + _name);
}

QString
uvPath()
{
  const QString path = QStandardPaths::findExecutable("uv");
  // The installer of uv only adds its folder to the PATH of the terminals
  return !path.isEmpty()
             ? path
             : QStandardPaths::findExecutable("uv", {QDir::home().filePath(".local/bin"), QDir::home().filePath(".cargo/bin")});
}

}  // namespace

RosBagDialog::RosBagDialog(QWidget* _parent)
    : QDialog(_parent)
{
  setWindowTitle("Images from ROS bags");
  resize(820, 800);
  auto* layout = new QVBoxLayout(this);

  m_form            = new QWidget;
  auto* form_layout = new QVBoxLayout(m_form);
  form_layout->setContentsMargins(0, 0, 0, 0);
  layout->addWidget(m_form, 3);

  form_layout->addWidget(new QLabel("ROS1 or ROS2 bags (several ones for a split recording)"));
  auto* bag_row = new QHBoxLayout;
  m_bags        = new QListWidget;
  m_bags->setSelectionMode(QAbstractItemView::ExtendedSelection);
  m_bags->setMaximumHeight(5 * fontMetrics().lineSpacing());
  bag_row->addWidget(m_bags, 1);
  auto* bag_buttons = new QVBoxLayout;
  auto* add_files   = new QPushButton("Add files...");
  auto* add_folder  = new QPushButton("Add a ROS2 folder...");
  m_remove          = new QPushButton("Remove");
  bag_buttons->addWidget(add_files);
  bag_buttons->addWidget(add_folder);
  bag_buttons->addWidget(m_remove);
  bag_buttons->addStretch();
  bag_row->addLayout(bag_buttons);
  form_layout->addLayout(bag_row);

  form_layout->addWidget(new QLabel("Check the image topic of each camera. The other cameras are registered with respect to camera 0."));
  auto* topic_row = new QHBoxLayout;
  m_topics        = new QTreeWidget;
  m_topics->setHeaderLabels({"Topic", "Camera", "Type", "Messages"});
  m_topics->setRootIsDecorated(false);
  m_topics->header()->setStretchLastSection(false);
  m_topics->header()->setSectionResizeMode(QHeaderView::ResizeToContents);
  m_topics->header()->setSectionResizeMode(kColTopic, QHeaderView::Stretch);
  topic_row->addWidget(m_topics, 1);
  auto* topic_buttons = new QVBoxLayout;
  m_up                = new QPushButton("Move up");
  m_down              = new QPushButton("Move down");
  m_up->setToolTip("The cameras are numbered from top to bottom");
  m_down->setToolTip(m_up->toolTip());
  topic_buttons->addWidget(m_up);
  topic_buttons->addWidget(m_down);
  topic_buttons->addStretch();
  topic_row->addLayout(topic_buttons);
  form_layout->addLayout(topic_row, 1);

  auto* options = new QFormLayout;
  m_rate        = new QDoubleSpinBox;
  m_rate->setObjectName("rate");
  m_rate->setRange(0., 1000.);
  m_rate->setSpecialValueText("All the images");
  m_rate->setSuffix(" images per second");
  m_rate->setValue(2.);
  m_rate->setToolTip("For each camera, preferably images that all the cameras have. 0 to extract all the images.");
  options->addRow("Keep", m_rate);

  m_tolerance = new QDoubleSpinBox;
  m_tolerance->setObjectName("tolerance");
  m_tolerance->setRange(0., 1000.);
  m_tolerance->setDecimals(3);
  m_tolerance->setSuffix(" ms");
  m_tolerance->setValue(1.);
  m_tolerance->setToolTip("Maximum time between images considered as simultaneous.\n"
                          "Increase it only if the cameras are triggered together, or if the target was still.");
  options->addRow("Synchronization tolerance", m_tolerance);

  m_bag_time = new QCheckBox("Use the recording time instead of the timestamps of the headers");
  m_bag_time->setToolTip("Less accurate: only for headers without valid timestamps");
  options->addRow("", m_bag_time);

  auto* output_row = new QHBoxLayout;
  m_output         = new QLineEdit;
  m_output->setObjectName("output");
  m_output->setPlaceholderText("The images are written in its cam0, cam1... subfolders");
  auto* browse = new QPushButton("Browse...");
  output_row->addWidget(m_output);
  output_row->addWidget(browse);
  options->addRow("Output folder", output_row);
  form_layout->addLayout(options);

  m_log = new QPlainTextEdit;
  m_log->setReadOnly(true);
  m_log->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
  layout->addWidget(m_log, 2);
  m_progress = new QProgressBar;
  m_progress->setValue(0);
  layout->addWidget(m_progress);
  m_status = new QLabel("Add a bag to list its image topics.");
  m_status->setWordWrap(true);
  m_status->setTextInteractionFlags(Qt::TextBrowserInteraction);
  m_status->setOpenExternalLinks(true);
  layout->addWidget(m_status);

  auto* buttons = new QHBoxLayout;
  m_extract     = new QPushButton("Extract the images");
  m_cancel      = new QPushButton("Cancel");
  m_use         = new QPushButton("Use these images for the calibration");
  auto* close   = new QPushButton("Close");
  buttons->addWidget(m_extract);
  buttons->addWidget(m_cancel);
  buttons->addStretch();
  buttons->addWidget(m_use);
  buttons->addWidget(close);
  layout->addLayout(buttons);
  // Otherwise, the Enter key in a field would trigger one of them
  for (auto* button : findChildren<QPushButton*>())
    button->setAutoDefault(false);

  connect(add_files, &QPushButton::clicked, this, [this] {
    const QStringList files
        = QFileDialog::getOpenFileNames(this, "Add ROS bags", {}, "ROS bags (*.bag *.db3 *.mcap);;All files (*)");
    if (!files.isEmpty())
      setBags(bags() + files);
  });
  connect(add_folder, &QPushButton::clicked, this, [this] {
    const QString dir = QFileDialog::getExistingDirectory(this, "Add a ROS2 bag (folder with a metadata.yaml)");
    if (!dir.isEmpty())
      setBags(bags() << dir);
  });
  connect(m_remove, &QPushButton::clicked, this, [this] {
    QStringList remaining;
    for (int i = 0; i < m_bags->count(); ++i)
      if (!m_bags->item(i)->isSelected())
        remaining << m_bags->item(i)->text();
    setBags(remaining);
  });
  connect(m_bags, &QListWidget::itemSelectionChanged, this, &RosBagDialog::updateButtons);
  connect(m_up, &QPushButton::clicked, this, [this] { moveTopic(-1); });
  connect(m_down, &QPushButton::clicked, this, [this] { moveTopic(1); });
  connect(m_topics, &QTreeWidget::itemChanged, this, &RosBagDialog::updateCameras);
  connect(m_topics, &QTreeWidget::currentItemChanged, this, &RosBagDialog::updateButtons);
  connect(browse, &QPushButton::clicked, this, [this] {
    const QString dir = QFileDialog::getExistingDirectory(this, "Output folder", m_output->text());
    if (!dir.isEmpty())
      m_output->setText(dir);
  });
  connect(m_extract, &QPushButton::clicked, this, &RosBagDialog::onExtractClicked);
  connect(m_cancel, &QPushButton::clicked, this, &RosBagDialog::cancel);
  connect(close, &QPushButton::clicked, this, &RosBagDialog::reject);
  connect(m_use, &QPushButton::clicked, this, [this] {
    emit imagesAccepted(m_folders);
    accept();
  });

  m_process.setProcessChannelMode(QProcess::MergedChannels);
  // Python does not write its output immediately otherwise
  auto env = QProcessEnvironment::systemEnvironment();
  env.insert("PYTHONUNBUFFERED", "1");
  env.insert("PYTHONIOENCODING", "utf-8");
  m_process.setProcessEnvironment(env);
  connect(&m_process, &QProcess::readyReadStandardOutput, this, &RosBagDialog::readOutput);
  connect(&m_process, &QProcess::errorOccurred, this, [this](const QProcess::ProcessError _error) {
    // The other errors are followed by the finished() signal of the process
    if (_error == QProcess::FailedToStart)
      onFinished(false, "Failed to start " + m_process.program() + ": " + m_process.errorString());
  });
  connect(&m_process,
          static_cast<void (QProcess::*)(int, QProcess::ExitStatus)>(&QProcess::finished),
          this,
          [this](const int _code, const QProcess::ExitStatus _status) {
            m_pending += '\n';
            readOutput();
            if (m_cancelled)
              onFinished(false, "Cancelled.");
            else if (_status != QProcess::NormalExit || _code != 0)
              onFinished(false, m_last_error.isEmpty() ? "The script failed: see the log above." : m_last_error);
            else
              onFinished(true, {});
          });

  updateButtons();
}

RosBagDialog::~RosBagDialog()
{
  m_process.disconnect(this);
  if (isRunning())
  {
    m_process.terminate();
    if (!m_process.waitForFinished(5000))
    {
      m_process.kill();
      m_process.waitForFinished(2000);
    }
  }
}

QStringList
RosBagDialog::bags() const
{
  QStringList list;
  for (int i = 0; i < m_bags->count(); ++i)
    list << m_bags->item(i)->text();
  return list;
}

QStringList
RosBagDialog::selectedTopics() const
{
  QStringList list;
  for (int i = 0; i < m_topics->topLevelItemCount(); ++i)
    if (m_topics->topLevelItem(i)->checkState(kColTopic) == Qt::Checked)
      list << m_topics->topLevelItem(i)->text(kColTopic);
  return list;
}

QString
RosBagDialog::outputPath() const
{
  return QDir(m_output->text()).absolutePath();
}

void
RosBagDialog::setBags(const QStringList& _bags)
{
  if (isRunning())
  {
    return;
  }
  m_bags->clear();
  for (const auto& bag : _bags)
  {
    const QString path = QFileInfo(bag).absoluteFilePath();
    if (!bags().contains(path))
      m_bags->addItem(path);
  }
  m_topics->clear();
  m_folders.clear();
  m_progress->reset();
  if (!_bags.isEmpty())
  {
    const QFileInfo bag(bags().first());
    m_output->setText(bag.absoluteDir().filePath((bag.isDir() ? bag.fileName() : bag.completeBaseName()) + "_images"));
    listTopics();
  }
  else
  {
    m_status->setText("Add a bag to list its image topics.");
  }
  updateButtons();
}

void
RosBagDialog::listTopics()
{
  m_is_listing        = true;
  const QString error = start({});
  m_status->setText(!error.isEmpty() ? error
                                     : "Reading the image topics... The first time, the Python packages are also installed.");
}

QString
RosBagDialog::start(const QStringList& _args)
{
  const QStringList paths   = bags();
  const bool        is_ros1 = isRos1Bag(paths.first());
  for (const auto& path : paths)
  {
    if (isRos1Bag(path) != is_ros1)
      return "ROS1 and ROS2 bags can not be used together.";
  }

  const QString script = scriptPath(is_ros1 ? "extract_ros1_bag.py" : "extract_ros2_bag.py");
  if (!QFileInfo::exists(script))
  {
    return "The script was not found: " + script;
  }
  const QString uv = uvPath();
  if (uv.isEmpty())
  {
    return "uv is required to read ROS bags: <a href=\"https://docs.astral.sh/uv/getting-started/installation/\">install "
           "it</a>, then add the bag again.";
  }

  m_pending.clear();
  m_last_error.clear();
  m_cancelled = false;
  const QStringList args = QStringList{"run", "--script", script} + paths + _args;
  m_log->setPlainText("$ " + commandLine(uv, args) + "\n");
  m_progress->setRange(0, 0);
  m_process.start(uv, args);
  updateButtons();
  return {};
}

void
RosBagDialog::onExtractClicked()
{
  // The script only replaces the images that it has written, and fails if there are other ones
  bool has_images = false;
  for (const auto& cam : QDir(outputPath()).entryList({"cam*"}, QDir::Dirs))
  {
    has_images |= !QDir(outputPath() + "/" + cam).entryList(QDir::Files).isEmpty();
  }
  if (has_images && !m_output->text().isEmpty()
      && QMessageBox::question(this,
                               "EZCalib",
                               "The images of the previous extraction will be deleted from this folder:\n\n" + outputPath()
                                   + "\n\nContinue?")
             != QMessageBox::Yes)
  {
    return;
  }

  const QString error = startExtraction(has_images);
  if (!error.isEmpty())
  {
    QMessageBox::warning(this, "EZCalib", error);
  }
}

QString
RosBagDialog::startExtraction(const bool _overwrite)
{
  if (isRunning())
  {
    return "A script is already running.";
  }
  const QStringList topics = selectedTopics();
  if (topics.isEmpty())
  {
    return "No topic is selected.";
  }
  if (m_output->text().isEmpty())
  {
    return "No output folder is selected.";
  }

  QStringList args = QStringList{"--topics"} + topics;
  args << "--output" << outputPath() << "--sync-tolerance" << QString::number(m_tolerance->value());
  if (m_rate->value() > 0.)
    args << "--rate" << QString::number(m_rate->value());
  if (m_bag_time->isChecked())
    args << "--bag-time";
  if (_overwrite)
    args << "--overwrite";

  m_is_listing = false;
  m_folders.clear();
  const QString error = start(args);
  if (error.isEmpty())
  {
    for (int i = 0; i < topics.size(); ++i)
      m_folders << QString("%1/cam%2").arg(outputPath()).arg(i);
    m_status->setText("Reading the timestamps of the images...");
  }
  return error;
}

void
RosBagDialog::cancel()
{
  if (!isRunning())
  {
    return;
  }
  m_cancelled = true;
  m_status->setText("Cancelling...");
  // uv forwards this signal to the script, which removes its images. It would leave it running if it was killed
  m_process.terminate();
}

void
RosBagDialog::reject()
{
  cancel();
  QDialog::reject();
}

void
RosBagDialog::readOutput()
{
  m_pending += m_process.readAllStandardOutput();
  const int end = static_cast<int>(m_pending.lastIndexOf('\n'));
  if (end < 0)
  {
    return;
  }
  QStringList log;
  for (const auto& line : QString::fromUtf8(m_pending.left(end)).split('\n'))
  {
    if (parseLine(line))
      log << line;
  }
  m_pending.remove(0, end + 1);
  if (!log.isEmpty())
    m_log->appendPlainText(log.join('\n'));
}

bool
RosBagDialog::parseLine(const QString& _line)
{
  static const QRegularExpression kTopic("^  (\\S+)  \\((\\S+), (\\d+) messages\\)$");
  static const QRegularExpression kTotal("^Writing (\\d+) images");
  static const QRegularExpression kProgress("^  (\\d+) / (\\d+)$");

  if (_line.startsWith("ERROR: "))
  {
    m_last_error = _line.mid(7);
  }
  else if (m_is_listing)
  {
    const auto match = kTopic.match(_line);
    if (match.hasMatch())
    {
      const QSignalBlocker blocker(m_topics);
      auto* item = new QTreeWidgetItem(m_topics, {match.captured(1), "", match.captured(2).section('/', -1), match.captured(3)});
      item->setCheckState(kColTopic, Qt::Unchecked);
    }
  }
  else if (kTotal.match(_line).hasMatch())
  {
    m_progress->setRange(0, kTotal.match(_line).captured(1).toInt());
    m_progress->setValue(0);
    m_status->setText("Writing the images...");
  }
  else if (kProgress.match(_line).hasMatch())
  {
    m_progress->setValue(kProgress.match(_line).captured(1).toInt());
    return false;
  }
  return true;
}

void
RosBagDialog::onFinished(const bool _success, const QString& _error)
{
  m_progress->setRange(0, 1);
  m_progress->setValue(_success ? 1 : 0);
  if (!_success)
  {
    m_folders.clear();
    m_status->setText(_error);
  }
  else if (m_is_listing)
  {
    // No choice to make
    if (m_topics->topLevelItemCount() == 1)
      m_topics->topLevelItem(0)->setCheckState(kColTopic, Qt::Checked);
    m_status->setText(m_topics->topLevelItemCount() > 0 ? "Check the topics of the cameras, then extract their images."
                                                        : "There is no image topic in this bag.");
  }
  else
  {
    m_status->setText(m_log->toPlainText().contains("WARNING: ")
                          ? "Done, but with warnings: read the log above before using these images."
                          : "Done! Written to " + outputPath());
  }
  updateCameras();
  emit scriptFinished(_success);
}

void
RosBagDialog::moveTopic(const int _offset)
{
  const int row = m_topics->indexOfTopLevelItem(m_topics->currentItem());
  if (row < 0 || row + _offset < 0 || row + _offset >= m_topics->topLevelItemCount())
  {
    return;
  }
  auto* item = m_topics->takeTopLevelItem(row);
  m_topics->insertTopLevelItem(row + _offset, item);
  m_topics->setCurrentItem(item);
  updateCameras();
}

void
RosBagDialog::updateCameras()
{
  {
    const QSignalBlocker blocker(m_topics);
    int                  nb_cams = 0;
    for (int i = 0; i < m_topics->topLevelItemCount(); ++i)
    {
      auto* item = m_topics->topLevelItem(i);
      item->setText(kColCamera,
                    item->checkState(kColTopic) == Qt::Checked ? QString("Camera %1").arg(nb_cams++) : QString());
    }
  }
  m_topics->viewport()->update();
  updateButtons();
}

void
RosBagDialog::updateButtons()
{
  const bool running = isRunning();
  const int  row     = m_topics->indexOfTopLevelItem(m_topics->currentItem());
  m_form->setEnabled(!running);
  m_remove->setEnabled(!m_bags->selectedItems().isEmpty());
  m_up->setEnabled(row > 0);
  m_down->setEnabled(row >= 0 && row + 1 < m_topics->topLevelItemCount());
  m_extract->setEnabled(!running && !selectedTopics().isEmpty());
  m_cancel->setEnabled(running);
  m_use->setEnabled(!running && !m_folders.isEmpty());
}
