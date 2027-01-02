#include "calib_config.hpp"

#include <QDir>
#include <QFileInfo>
#include <QLocale>
#include <QSaveFile>
#include <algorithm>
#include <functional>
#include <opencv2/core.hpp>
#include <stdexcept>

namespace
{

// Shortest text that gives back exactly the same number
QString
toText(const double _val)
{
  const QString text = QString::number(_val, 'g', QLocale::FloatingPointShortest);
  return text.contains('.') || text.contains('e') ? text : text + ".0";
}

QString
quoted(QString _text)
{
  return '"' + _text.replace('\\', "\\\\").replace('"', "\\\"") + '"';
}

}  // namespace

QStringList
listImages(const QString& _folder)
{
  if (_folder.isEmpty())
  {
    return {};
  }

  // Same extensions and order as EZCalibrator::runCalibration()
  static const QStringList kExtensions = {"png", "jpg", "jpeg", "PNG", "JPG", "JPEG"};

  QStringList images;
  for (const auto& name : QDir(_folder).entryList(QDir::Files | QDir::Hidden, QDir::Unsorted))
  {
    const int dot = name.lastIndexOf('.');
    if (dot > 0 && kExtensions.contains(name.mid(dot + 1)))
    {
      images << name;
    }
  }
  std::sort(
      images.begin(), images.end(), [](const QString& _a, const QString& _b) { return _a.toUtf8() < _b.toUtf8(); });
  return images;
}

QString
CalibConfig::checkInputs() const
{
  QStringList first_images;
  for (size_t i = 0; i < v_cameras.size(); ++i)
  {
    const auto&   cam  = v_cameras[i];
    const QString name = QString("Camera %1: ").arg(i);

    if (cam.images_folder.isEmpty())
    {
      return name + "choose the folder of its images.";
    }
    if (!QFileInfo(cam.images_folder).isDir())
    {
      return name + "the image folder does not exist.";
    }
    const QStringList images = listImages(cam.images_folder);
    if (images.isEmpty())
    {
      return name + "there is no png or jpg image in its folder.";
    }
    if (cam.dist_model.isEmpty())
    {
      return name + "choose a distortion model.";
    }
    if (!(cam.prior_fov >= 1. && cam.prior_fov < 180.))
    {
      return name + "the prior field of view must be at least 1 and below 180 degrees.";
    }

    if (i == 0)
    {
      first_images = images;
    }
    else if (std::none_of(
                 images.begin(), images.end(), [&](const QString& _img) { return first_images.contains(_img); }))
    {
      return name
             + "no image has the same name as an image of camera 0. Images taken simultaneously must have the same "
               "name.";
    }
  }

  const int min_size = target_type == "chessboard" ? 3 : 1;
  if (target_nb_rows < min_size || target_nb_cols < min_size)
  {
    return QString("The target must have at least %1 rows and columns.").arg(min_size);
  }
  if (target_type == "chessboard" ? !(square_size > 0.) : !(tag_size > 0. && tag_space > 0.))
  {
    return "The sizes of the target must be positive.";
  }
  if (target_type == "aprilgrid" && subpix_window_ratio && !(*subpix_window_ratio > 0. && *subpix_window_ratio <= 1.))
  {
    return "The window ratio must be above 0 and at most 1. Leave it empty to use the default value.";
  }
  if (max_blur && !(*max_blur >= 0.))
  {
    return "The maximum blur must be positive. Leave it empty to use all the images.";
  }
  return {};
}

void
CalibConfig::save(const QString& _path) const
{
  // A single camera is written without list, as in the config files provided as examples
  const auto writeCamParam = [&](const QString& _key, const std::function<QString(const CameraConfig&)>& _get) {
    QString text = "\n" + _key + ":";
    if (v_cameras.size() == 1)
    {
      return text + " " + _get(v_cameras[0]) + "\n";
    }
    for (const auto& cam : v_cameras)
    {
      text += "\n  - " + _get(cam);
    }
    return text + "\n";
  };

  QString text = "%YAML 1.0\n---\n";
  text += writeCamParam("input_images_folder", [](const CameraConfig& _cam) { return quoted(_cam.images_folder); });
  text += "\n# (if 0: fx != fy)";
  text
      += writeCamParam("use_mono_focal", [](const CameraConfig& _cam) { return QString::number(_cam.use_mono_focal); });
  text += "\n# (rad1, rad2, rad3, radtan4, radtan5, radtan8, kannalabrandt)";
  text += writeCamParam("dist_model", [](const CameraConfig& _cam) { return quoted(_cam.dist_model); });
  text += "\n# Prior FOV of the camera in degrees";
  text += writeCamParam("prior_fov", [](const CameraConfig& _cam) { return toText(_cam.prior_fov); });

  text += "\n# (chessboard / aprilgrid)\ntarget_type: " + quoted(target_type) + "\n";
  text += "\ntarget_nb_rows: " + QString::number(target_nb_rows);
  text += "\ntarget_nb_cols: " + QString::number(target_nb_cols) + "\n";
  if (target_type == "chessboard")
  {
    text += "\nsquare_size: " + toText(square_size) + "\n";
  }
  else
  {
    text += "\n# tag_space: ratio of the space between tags wrt. the size of the tags";
    text += "\ntag_size: " + toText(tag_size);
    text += "\ntag_space: " + toText(tag_space) + "\n";
    if (adaptive_subpix_window)
    {
      text += "\n# Corner refinement window: 1 to adapt it to the size of the tags in the images, 0 for a fixed one";
      text += "\nadaptive_subpix_window: " + QString::number(*adaptive_subpix_window) + "\n";
    }
    if (subpix_window_ratio)
    {
      text += "\n# Lower for smaller adaptive windows";
      text += "\nsubpix_window_ratio: " + toText(*subpix_window_ratio) + "\n";
    }
  }
  if (refine_intrinsics)
  {
    text += "\n# With several cameras: 1 to refine the intrinsics and the distortion all together, 0 to keep the ones of each "
            "camera alone";
    text += "\nrefine_intrinsics: " + QString::number(*refine_intrinsics) + "\n";
  }
  if (max_blur)
  {
    text += "\n# The images with a higher blur (length of the motion, in pixels) are not used. 0 to use all of them";
    text += "\nmax_blur: " + toText(*max_blur) + "\n";
  }
  text += "\ndebug: " + QString::number(debug) + "\n";

  QSaveFile file(_path);
  if (!file.open(QIODevice::WriteOnly) || file.write(text.toUtf8()) < 0 || !file.commit())
  {
    throw std::runtime_error("Failed to write " + _path.toStdString() + ": " + file.errorString().toStdString());
  }
}

CalibConfig
CalibConfig::load(const QString& _path)
{
  try
  {
    const cv::FileStorage file(_path.toStdString(), cv::FileStorage::READ);
    if (!file.isOpened())
    {
      throw std::runtime_error("the file can not be opened");
    }

    const auto get = [&](const char* _key) {
      const cv::FileNode node = file[_key];
      if (node.empty())
      {
        throw std::runtime_error(std::string("missing parameter ") + _key);
      }
      return node;
    };

    CalibConfig config;

    const cv::FileNode folders = get("input_images_folder"), mono = get("use_mono_focal"), models = get("dist_model"),
                       fovs = get("prior_fov");

    const bool   is_seq  = folders.isSeq();
    const size_t nb_cams = is_seq ? folders.size() : 1;
    if (is_seq)
    {
      for (const auto& node : {mono, models, fovs})
      {
        if (!node.isSeq() || node.size() != nb_cams)
        {
          throw std::runtime_error("each camera parameter must have as many values as there are image folders");
        }
      }
    }

    config.v_cameras.resize(nb_cams);
    for (size_t i = 0; i < nb_cams; ++i)
    {
      const auto at      = [&](const cv::FileNode& _node) { return is_seq ? _node[static_cast<int>(i)] : _node; };
      auto&      cam     = config.v_cameras[i];
      cam.images_folder  = QString::fromStdString(at(folders).string());
      cam.use_mono_focal = static_cast<int>(at(mono)) != 0;
      cam.dist_model     = QString::fromStdString(at(models).string());
      cam.prior_fov      = at(fovs).real();
    }

    config.target_type = QString::fromStdString(get("target_type").string());
    if (config.target_type != "chessboard" && config.target_type != "aprilgrid")
    {
      throw std::runtime_error("unknown target type " + config.target_type.toStdString());
    }
    config.target_nb_rows = static_cast<int>(get("target_nb_rows"));
    config.target_nb_cols = static_cast<int>(get("target_nb_cols"));
    if (config.target_type == "chessboard")
    {
      config.square_size = get("square_size").real();
    }
    else
    {
      config.tag_size  = get("tag_size").real();
      config.tag_space = get("tag_space").real();

      const cv::FileNode adaptive = file["adaptive_subpix_window"], ratio = file["subpix_window_ratio"];
      if (!adaptive.empty())
        config.adaptive_subpix_window = static_cast<int>(adaptive) != 0;
      if (!ratio.empty())
        config.subpix_window_ratio = ratio.real();
    }
    const cv::FileNode refine = file["refine_intrinsics"];
    if (!refine.empty())
      config.refine_intrinsics = static_cast<int>(refine) != 0;
    const cv::FileNode blur = file["max_blur"];
    if (!blur.empty())
      config.max_blur = blur.real();
    config.debug = static_cast<int>(file["debug"]) != 0;

    return config;
  }
  catch (const std::exception& e)
  {
    throw std::runtime_error("Failed to read the config " + _path.toStdString() + ": " + e.what());
  }
}
