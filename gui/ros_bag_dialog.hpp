#pragma once

#include <QDialog>
#include <QProcess>
#include <QStringList>

class QCheckBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QListWidget;
class QPlainTextEdit;
class QProgressBar;
class QPushButton;
class QTreeWidget;
class QTreeWidgetItem;

// Extracts the images of ROS bags with the same scripts as from a terminal (see the scripts folder)
class RosBagDialog : public QDialog
{
  Q_OBJECT

public:
  explicit RosBagDialog(QWidget* _parent = nullptr);
  ~RosBagDialog() override;

  // Replaces the bags and lists their image topics
  void setBags(const QStringList& _bags);

  // Returns an explanation if the extraction can not be started.
  // _overwrite: replace the images of a previous extraction
  QString startExtraction(bool _overwrite);

  void cancel();
  bool isRunning() const
  {
    return m_process.state() != QProcess::NotRunning;
  }

  void reject() override;

signals:
  void scriptFinished(bool _success);
  void imagesAccepted(const QStringList& _folders);  // Folder of each camera

private:
  QString     start(const QStringList& _args);  // Returns an explanation on failure
  void        listTopics();
  void        onExtractClicked();
  void        onFinished(bool _success, const QString& _error);
  void        readOutput();
  bool        parseLine(const QString& _line);  // Returns false if the line is not worth a place in the log
  void        moveTopic(int _offset);
  void        updateCameras();
  void        updateButtons();
  QStringList bags() const;
  QStringList selectedTopics() const;
  QString     outputPath() const;

  QWidget*        m_form;
  QListWidget*    m_bags;
  QTreeWidget*    m_topics;
  QLineEdit*      m_output;
  QDoubleSpinBox *m_rate, *m_tolerance;
  QCheckBox*      m_bag_time;
  QPlainTextEdit* m_log;
  QProgressBar*   m_progress;
  QLabel*         m_status;
  QPushButton *   m_remove, *m_up, *m_down, *m_extract, *m_cancel, *m_use;

  QProcess    m_process;
  QByteArray  m_pending;
  QString     m_last_error;
  bool        m_cancelled = false;
  bool        m_is_listing = false;
  QStringList m_folders;  // Results of the last extraction
};
