/*
 * Copyright 2015-2019 CNRS-UM LIRMM, CNRS-AIST JRL
 */

#pragma once

/** This file contains classes that are used to configure the visual styles of
 * various elements in the GUI */

#include <mc_rtc/Configuration.h>
#include <mc_rtc/logging.h>
#include <mc_rtc_gui/api.h>

#include <optional>

namespace mc_rtc
{

namespace gui
{
struct MC_RTC_GUI_DLLAPI Color
{
  Color() {}
  Color(double r, double g, double b, double a = 1.0) : r(r), g(g), b(b), a(a) {}
  Color(const Eigen::Vector3d & color) : r(color.x()), g(color.y()), b(color.z()) {}
  Color(const Eigen::Vector4d & color) : r(color.x()), g(color.y()), b(color.z()), a(color[3]) {}
  Color(const mc_rtc::Configuration & config) { fromConfig(config); }
  double r = 1.0;
  double g = 0.0;
  double b = 0.0;
  double a = 1.0;

  bool operator==(const Color & rhs) const { return r == rhs.r && g == rhs.g && b == rhs.b && a == rhs.a; }

  bool operator!=(const Color & rhs) const { return !(*this == rhs); }

  void fromMessagePack(const mc_rtc::Configuration & config)
  {
    std::array<double, 4> data = config;
    r = data[0];
    g = data[1];
    b = data[2];
    a = data[3];
  }

  void fromConfig(const mc_rtc::Configuration & config)
  {
    try
    {
      std::array<double, 4> color = config;
      r = color[0];
      g = color[1];
      b = color[2];
      a = color[3];
    }
    catch(mc_rtc::Configuration::Exception & e)
    {
      e.silence();
      try
      {
        std::string color = config;
        if(ColorMap.count(color)) { *this = ColorMap.at(color); }
        else
        {
          auto msg = fmt::format("No color named {} ", color);
          mc_rtc::log::error(msg);
          throw mc_rtc::Configuration::Exception(msg, config);
        }
      }
      catch(mc_rtc::Configuration::Exception & e)
      {
        e.silence();
        auto msg = std::string{"Color is neither an array of size 4, nor a valid color string, attempted to extract "}
                   + config.dump(true, true);
        mc_rtc::log::error(msg);
        throw mc_rtc::Configuration::Exception(msg, config);
      }
    }
  }

  mc_rtc::Configuration saveConfig() const
  {
    auto conf = mc_rtc::Configuration::rootArray();
    conf.push(r);
    conf.push(g);
    conf.push(b);
    conf.push(a);
    return conf;
  }

  static constexpr size_t write_size() { return 1; }

  void write(mc_rtc::MessagePackBuilder & builder) const
  {
    builder.start_array(4);
    builder.write(r);
    builder.write(g);
    builder.write(b);
    builder.write(a);
    builder.finish_array();
  }

  static const Color White;
  static const Color Black;
  static const Color Red;
  static const Color Green;
  static const Color Blue;
  static const Color Cyan;
  static const Color Magenta;
  static const Color Yellow;
  static const Color Gray;
  static const Color LightGray;
  static const std::map<std::string, Color> ColorMap;
};
} // namespace gui

template<>
struct ConfigurationLoader<mc_rtc::gui::Color>
{
  static mc_rtc::gui::Color load(const mc_rtc::Configuration & config)
  {
    mc_rtc::gui::Color color;
    color.fromConfig(config);
    return color;
  }

  static mc_rtc::Configuration save(const mc_rtc::gui::Color & color) { return color.saveConfig(); }
};

namespace gui
{
enum class LineStyle
{
  Solid,
  Dotted
};

struct MC_RTC_GUI_DLLAPI LineConfig
{
  Color color = {1, 0, 0};
  double width = 0.01;
  LineStyle style = LineStyle::Solid;

  LineConfig() {}
  LineConfig(const Color & color, double width = 0.01, const LineStyle & style = LineStyle::Solid)
  : color(color), width(width), style(style)
  {
  }
  LineConfig(const mc_rtc::Configuration & config) { fromConfig(config); }

  void fromMessagePack(const mc_rtc::Configuration & config)
  {
    color.fromMessagePack(config[0]);
    width = config[1];
    style = LineStyle(static_cast<typename std::underlying_type<LineStyle>::type>(config[2]));
  }

  void fromConfig(const mc_rtc::Configuration & config)
  {
    config("color", color);
    config("width", width);
    if(config.has("style"))
    {
      auto s = config("style");
      if(s == "solid") { style = LineStyle::Solid; }
      else if(s == "dotted") { style = LineStyle::Dotted; }
    }
  }

  mc_rtc::Configuration saveConfig() const
  {
    mc_rtc::Configuration config;
    config.add("color", color);
    config.add("width", width);
    if(style == LineStyle::Solid) { config.add("style", "solid"); }
    else if(style == LineStyle::Dotted) { config.add("style", "dotted"); }
    return config;
  }

  static constexpr size_t write_size() { return 1; }

  void write(mc_rtc::MessagePackBuilder & out) const
  {
    out.start_array(3);
    color.write(out);
    out.write(width);
    out.write(static_cast<typename std::underlying_type<LineStyle>::type>(style));
    out.finish_array();
  }
};
} // namespace gui

template<>
struct ConfigurationLoader<mc_rtc::gui::LineConfig>
{
  static mc_rtc::gui::LineConfig load(const mc_rtc::Configuration & config)
  {
    mc_rtc::gui::LineConfig line;
    line.fromConfig(config);
    return line;
  }

  static mc_rtc::Configuration save(const mc_rtc::gui::LineConfig & line) { return line.saveConfig(); }
};

namespace gui
{
struct MC_RTC_GUI_DLLAPI ArrowConfig
{
  ArrowConfig() : color(0., 1., 0.) {}
  ArrowConfig(const Color & color) : color(color) {}
  ArrowConfig(const mc_rtc::Configuration & config) { fromConfig(config); };

  void fromMessagePack(const mc_rtc::Configuration & config)
  {
    head_diam = config[0];
    head_len = config[1];
    shaft_diam = config[2];
    scale = config[3];
    start_point_scale = config[4];
    end_point_scale = config[5];
    color.fromMessagePack(config[6]);
  }

  void fromConfig(const mc_rtc::Configuration & config)
  {
    config("head_diam", head_diam);
    config("head_len", head_len);
    config("shaft_diam", shaft_diam);
    config("scale", scale);
    config("start_point_scale", start_point_scale);
    config("end_point_scale", end_point_scale);
    config("color", color);
  }

  mc_rtc::Configuration saveConfig() const
  {
    mc_rtc::Configuration conf;
    conf.add("head_diam", head_diam);
    conf.add("head_len", head_len);
    conf.add("shaft_diam", shaft_diam);
    conf.add("scale", scale);
    conf.add("start_point_scale", start_point_scale);
    conf.add("end_point_scale", end_point_scale);
    conf.add("color", color);
    return conf;
  }

  static constexpr size_t write_size() { return 1; }

  void write(mc_rtc::MessagePackBuilder & out) const
  {
    out.start_array(7);
    out.write(head_diam);
    out.write(head_len);
    out.write(shaft_diam);
    out.write(scale);
    out.write(start_point_scale);
    out.write(end_point_scale);
    color.write(out);
    out.finish_array();
  }

  double head_diam = 0.015;
  double head_len = 0.05;
  double shaft_diam = 0.015;
  double scale = 0.0015;
  double start_point_scale = 0.0;
  double end_point_scale = 0.0;
  Color color;
};
} // namespace gui

template<>
struct ConfigurationLoader<mc_rtc::gui::ArrowConfig>
{
  static mc_rtc::gui::ArrowConfig load(const mc_rtc::Configuration & config)
  {
    mc_rtc::gui::ArrowConfig arrow;
    arrow.fromConfig(config);
    return arrow;
  }

  static mc_rtc::Configuration save(const mc_rtc::gui::ArrowConfig & arrow) { return arrow.saveConfig(); }
};

namespace gui
{
struct ForceConfig : public ArrowConfig
{
  ForceConfig() : ArrowConfig() {}
  ForceConfig(const Color & color) : ArrowConfig(color) {}
  ForceConfig(const mc_rtc::Configuration & config) { fromConfig(config); };

  void fromMessagePack(const mc_rtc::Configuration & config)
  {
    ArrowConfig::fromMessagePack(config[0]);
    force_scale = config[1];
  }

  void fromConfig(const mc_rtc::Configuration & config)
  {
    ArrowConfig::fromConfig(config);
    config("force_scale", force_scale);
  }

  mc_rtc::Configuration saveConfig() const
  {
    mc_rtc::Configuration conf = ArrowConfig::saveConfig();
    conf.add("force_scale", force_scale);
    return conf;
  }

  static constexpr size_t write_size() { return 1; }

  void write(mc_rtc::MessagePackBuilder & out) const
  {
    out.start_array(2);
    ArrowConfig::write(out);
    out.write(force_scale);
    out.finish_array();
  }

  double force_scale = 0.0015;
};

} // namespace gui

template<>
struct ConfigurationLoader<mc_rtc::gui::ForceConfig>
{
  static mc_rtc::gui::ForceConfig load(const mc_rtc::Configuration & config)
  {
    mc_rtc::gui::ForceConfig force;
    force.fromConfig(config);
    return force;
  }

  static mc_rtc::Configuration save(const mc_rtc::gui::ForceConfig & force) { return force.saveConfig(); }
};

namespace gui
{
struct PointConfig
{
  PointConfig() {}
  PointConfig(const Color & color, double scale = 0.02) : color(color), scale(scale) {}
  PointConfig(const mc_rtc::Configuration & config) { fromConfig(config); }

  void fromMessagePack(const mc_rtc::Configuration & config)
  {
    color.fromMessagePack(config[0]);
    scale = config[1];
  }

  void fromConfig(const mc_rtc::Configuration & config)
  {
    config("scale", scale);
    config("color", color);
  }

  mc_rtc::Configuration saveConfig() const
  {
    mc_rtc::Configuration conf;
    conf.add("color", color);
    conf.add("scale", scale);
    return conf;
  }

  static constexpr size_t write_size() { return 1; }

  void write(mc_rtc::MessagePackBuilder & out) const
  {
    out.start_array(2);
    color.write(out);
    out.write(scale);
    out.finish_array();
  }

  Color color;
  double scale = 0.02;
};
} // namespace gui

template<>
struct ConfigurationLoader<mc_rtc::gui::PointConfig>
{
  static mc_rtc::gui::PointConfig load(const mc_rtc::Configuration & config)
  {
    mc_rtc::gui::PointConfig point;
    point.fromConfig(config);
    return point;
  }

  static mc_rtc::Configuration save(const mc_rtc::gui::PointConfig & point) { return point.saveConfig(); }
};

namespace gui
{

struct MC_RTC_GUI_DLLAPI PolyhedronConfig
{
  PolyhedronConfig() {}

  PolyhedronConfig(const mc_rtc::Configuration & config) { fromConfig(config); }

  void fromConfig(const mc_rtc::Configuration & config)
  {
    config("triangle_color", triangle_color);
    config("show_triangle", show_triangle);
    config("use_triangle_color", use_triangle_color);
    config("edges", edge_config);
    config("show_edges", show_edges);
    config("fixed_edge_color", fixed_edge_color);
    config("vertices", vertices_config);
    config("show_vertices", show_vertices);
    config("fixed_vertices_color", fixed_vertices_color);
  }

  mc_rtc::Configuration saveConfig() const
  {
    mc_rtc::Configuration conf;
    conf.add("triangle_color", triangle_color);
    conf.add("show_triangle", show_triangle);
    conf.add("use_triangle_color", use_triangle_color);
    conf.add("edges", edge_config);
    conf.add("show_edges", show_edges);
    conf.add("fixed_edge_color", fixed_edge_color);
    conf.add("vertices", vertices_config);
    conf.add("show_vertices", show_vertices);
    conf.add("fixed_vertices_color", fixed_vertices_color);
    return conf;
  }

  void fromMessagePack(const mc_rtc::Configuration & config)
  {
    triangle_color.fromMessagePack(config[0]);
    show_triangle = config[1];
    use_triangle_color = config[2];
    edge_config.fromMessagePack(config[3]);
    show_edges = config[4];
    fixed_edge_color = config[5];
    vertices_config.fromMessagePack(config[6]);
    show_vertices = config[7];
    fixed_vertices_color = config[8];
  }

  static constexpr size_t write_size() { return 1; }

  void write(mc_rtc::MessagePackBuilder & out) const
  {
    out.start_array(9);
    triangle_color.write(out);
    out.write(show_triangle);
    out.write(use_triangle_color);

    edge_config.write(out);
    out.write(show_edges);
    out.write(fixed_edge_color);

    vertices_config.write(out);
    out.write(show_vertices);
    out.write(fixed_vertices_color);
    out.finish_array();
  }

  ///< Default triangle face color
  Color triangle_color;
  bool show_triangle = true;
  ///< When true, use triangle face color from triangle_color. Else interpolate between each vertex color
  bool use_triangle_color = false;
  LineConfig edge_config;
  bool show_edges = true;
  ///< When true, use edge colors from edges_config. Else interpolate between each vertex color
  bool fixed_edge_color = true;
  PointConfig vertices_config;
  bool show_vertices = true;
  ///< When true, use vertices colors from vertices_config. Else use the vertex color
  ///< passed along with the triangles
  bool fixed_vertices_color = true;
};

/** Provides full information about a robot kinematic and dynamic state */
struct MC_RTC_GUI_DLLAPI RobotMsgData
{
  RobotMsgData() = default;
  RobotMsgData(const std::vector<std::string> & params,
               const Eigen::VectorXd & q,
               const Eigen::VectorXd & alpha,
               const Eigen::VectorXd & alphaD,
               const Eigen::VectorXd & tau,
               const std::vector<sva::ForceVecd> & forces,
               const sva::PTransformd & posW)
  : parameters(params), q(q), alpha(alpha), alphaD(alphaD), tau(tau), forces(forces), posW(posW)
  {
  }

  std::vector<std::string> parameters;
  Eigen::VectorXd q;
  Eigen::VectorXd alpha;
  Eigen::VectorXd alphaD;
  Eigen::VectorXd tau;
  std::vector<sva::ForceVecd> forces;
  sva::PTransformd posW;
};

} // namespace gui

template<>
struct ConfigurationLoader<mc_rtc::gui::PolyhedronConfig>
{
  static mc_rtc::gui::PolyhedronConfig load(const mc_rtc::Configuration & config)
  {
    mc_rtc::gui::PolyhedronConfig polyhedron;
    polyhedron.fromConfig(config);
    return polyhedron;
  }

  static mc_rtc::Configuration save(const mc_rtc::gui::PolyhedronConfig & polyhedron)
  { return polyhedron.saveConfig(); }
};

namespace gui
{

/** Ranges of a Pad2D element: the pad covers [xMin, xMax] x [yMin, yMax]
 *
 * With Pad2DConfig::Shape::Disk the pad is the ellipse inscribed in that rectangle (a disk when both ranges have the
 * same length). The range can change at every update (see Pad2D), e.g. to follow the size of a workspace slice.
 */
struct MC_RTC_GUI_DLLAPI Pad2DRange
{
  Pad2DRange() {}
  /** Symmetric range: [-radius, radius] on both axes */
  Pad2DRange(double radius) : xMin(-radius), xMax(radius), yMin(-radius), yMax(radius) {}
  Pad2DRange(double xMin, double xMax, double yMin, double yMax) : xMin(xMin), xMax(xMax), yMin(yMin), yMax(yMax) {}
  Pad2DRange(const mc_rtc::Configuration & config) { fromConfig(config); }

  double xMin = -1.0;
  double xMax = 1.0;
  double yMin = -1.0;
  double yMax = 1.0;

  bool operator==(const Pad2DRange & rhs) const
  { return xMin == rhs.xMin && xMax == rhs.xMax && yMin == rhs.yMin && yMax == rhs.yMax; }
  bool operator!=(const Pad2DRange & rhs) const { return !(*this == rhs); }

  void fromMessagePack(const mc_rtc::Configuration & config)
  {
    xMin = config[0];
    xMax = config[1];
    yMin = config[2];
    yMax = config[3];
  }

  /** Load from a number (radius), an array [xMin, xMax, yMin, yMax] or an object {xMin, xMax, yMin, yMax} */
  void fromConfig(const mc_rtc::Configuration & config)
  {
    if(config.isNumeric())
    {
      *this = Pad2DRange(static_cast<double>(config));
      return;
    }
    if(config.isArray())
    {
      if(config.size() != 4)
      {
        mc_rtc::log::error_and_throw("Pad2DRange: an array range must be [xMin, xMax, yMin, yMax], got {} values",
                                     config.size());
      }
      fromMessagePack(config);
      return;
    }
    config("xMin", xMin);
    config("xMax", xMax);
    config("yMin", yMin);
    config("yMax", yMax);
  }

  mc_rtc::Configuration saveConfig() const
  {
    mc_rtc::Configuration conf;
    conf.add("xMin", xMin);
    conf.add("xMax", xMax);
    conf.add("yMin", yMin);
    conf.add("yMax", yMax);
    return conf;
  }

  static constexpr size_t write_size() { return 1; }

  void write(mc_rtc::MessagePackBuilder & out) const
  {
    out.start_array(4);
    out.write(xMin);
    out.write(xMax);
    out.write(yMin);
    out.write(yMax);
    out.finish_array();
  }
};

/** A vertical slider shown next to a Pad2D element (e.g. a height for a pad in the horizontal plane) */
struct MC_RTC_GUI_DLLAPI Pad2DSliderConfig
{
  Pad2DSliderConfig() {}
  Pad2DSliderConfig(const std::string & label, double min, double max) : label(label), min(min), max(max) {}

  /** Shown above the slider */
  std::string label;
  /** Bottom of the slider */
  double min = 0.0;
  /** Top of the slider */
  double max = 1.0;

  bool operator==(const Pad2DSliderConfig & rhs) const
  { return label == rhs.label && min == rhs.min && max == rhs.max; }
  bool operator!=(const Pad2DSliderConfig & rhs) const { return !(*this == rhs); }

  void fromMessagePack(const mc_rtc::Configuration & config)
  {
    label = static_cast<std::string>(config[0]);
    min = config[1];
    max = config[2];
  }

  void fromConfig(const mc_rtc::Configuration & config)
  {
    config("label", label);
    config("min", min);
    config("max", max);
    if(min > max) { mc_rtc::log::error_and_throw("Pad2DSliderConfig: min ({}) > max ({})", min, max); }
  }

  mc_rtc::Configuration saveConfig() const
  {
    mc_rtc::Configuration conf;
    conf.add("label", label);
    conf.add("min", min);
    conf.add("max", max);
    return conf;
  }

  void write(mc_rtc::MessagePackBuilder & out) const
  {
    out.start_array(3);
    out.write(label);
    out.write(min);
    out.write(max);
    out.finish_array();
  }
};

/** Static appearance and behaviour of a Pad2D element
 *
 * The client draws x to the right and y upwards. Each edge can be labelled, e.g. {"left", "right", "down", "up"}.
 */
struct MC_RTC_GUI_DLLAPI Pad2DConfig
{
  enum class Shape
  {
    /** Ellipse inscribed in the range (a disk for equal ranges) */
    Disk = 0,
    /** The whole range */
    Rectangle = 1
  };

  Pad2DConfig() {}
  Pad2DConfig(const mc_rtc::Configuration & config) { fromConfig(config); }

  /** Shape of the pad */
  Shape shape = Shape::Disk;
  /** Labels of the left (xMin), right (xMax), bottom (yMin) and top (yMax) edges; empty: none */
  std::string xMinLabel;
  std::string xMaxLabel;
  std::string yMinLabel;
  std::string yMaxLabel;
  /** If true, the client keeps the point inside the shape */
  bool clamp = true;
  /** If true, the client sends the point while it is dragged; otherwise only when it is released */
  bool continuous = true;
  /** Color of the point */
  Color color = Color(0.0, 0.45, 0.85);
  /** Area drawn by the client, at a fixed scale; unset: the range, so the shape always fills the pad. Set it (e.g. to
   * the largest range) to see a changing range grow and shrink; the client shows its outline */
  std::optional<Pad2DRange> view;
  /** If true, the client shows the point's coordinates under the pad */
  bool showValue = true;
  /** A vertical slider on the right of the pad; its value comes from the element (see Pad2D); unset: none */
  std::optional<Pad2DSliderConfig> slider;

  void fromMessagePack(const mc_rtc::Configuration & config)
  {
    shape = static_cast<Shape>(static_cast<int>(config[0]));
    xMinLabel = static_cast<std::string>(config[1]);
    xMaxLabel = static_cast<std::string>(config[2]);
    yMinLabel = static_cast<std::string>(config[3]);
    yMaxLabel = static_cast<std::string>(config[4]);
    clamp = config[5];
    continuous = config[6];
    color.fromMessagePack(config[7]);
    view.reset();
    if(config.size() > 8 && config[8].size() == 4)
    {
      view = Pad2DRange{};
      view->fromMessagePack(config[8]);
    }
    showValue = config.size() > 9 ? static_cast<bool>(config[9]) : true;
    slider.reset();
    if(config.size() > 10 && config[10].size() == 3)
    {
      slider = Pad2DSliderConfig{};
      slider->fromMessagePack(config[10]);
    }
  }

  void fromConfig(const mc_rtc::Configuration & config)
  {
    if(config.has("shape"))
    {
      std::string s = config("shape");
      if(s == "disk") { shape = Shape::Disk; }
      else if(s == "rectangle") { shape = Shape::Rectangle; }
      else
      {
        mc_rtc::log::error_and_throw("Pad2DConfig: shape must be disk or rectangle, got {}", s);
      }
    }
    config("xMinLabel", xMinLabel);
    config("xMaxLabel", xMaxLabel);
    config("yMinLabel", yMinLabel);
    config("yMaxLabel", yMaxLabel);
    config("clamp", clamp);
    config("continuous", continuous);
    // Not config("color", color): that would ignore an invalid color
    if(config.has("color")) { color = config("color"); }
    if(config.has("view"))
    {
      view = Pad2DRange{};
      view->fromConfig(config("view"));
    }
    config("showValue", showValue);
    if(config.has("slider"))
    {
      slider = Pad2DSliderConfig{};
      slider->fromConfig(config("slider"));
    }
  }

  mc_rtc::Configuration saveConfig() const
  {
    mc_rtc::Configuration conf;
    conf.add("shape", shape == Shape::Disk ? "disk" : "rectangle");
    conf.add("xMinLabel", xMinLabel);
    conf.add("xMaxLabel", xMaxLabel);
    conf.add("yMinLabel", yMinLabel);
    conf.add("yMaxLabel", yMaxLabel);
    conf.add("clamp", clamp);
    conf.add("continuous", continuous);
    conf.add("color", color);
    if(view) { conf.add("view", view->saveConfig()); }
    conf.add("showValue", showValue);
    if(slider) { conf.add("slider", slider->saveConfig()); }
    return conf;
  }

  static constexpr size_t write_size() { return 1; }

  void write(mc_rtc::MessagePackBuilder & out) const
  {
    out.start_array(11);
    out.write(static_cast<int>(shape));
    out.write(xMinLabel);
    out.write(xMaxLabel);
    out.write(yMinLabel);
    out.write(yMaxLabel);
    out.write(clamp);
    out.write(continuous);
    color.write(out);
    if(view) { view->write(out); }
    else
    {
      out.start_array(0);
      out.finish_array();
    }
    out.write(showValue);
    if(slider) { slider->write(out); }
    else
    {
      out.start_array(0);
      out.finish_array();
    }
    out.finish_array();
  }
};

} // namespace gui

template<>
struct ConfigurationLoader<mc_rtc::gui::Pad2DRange>
{
  static mc_rtc::gui::Pad2DRange load(const mc_rtc::Configuration & config) { return {config}; }

  static mc_rtc::Configuration save(const mc_rtc::gui::Pad2DRange & range) { return range.saveConfig(); }
};

template<>
struct ConfigurationLoader<mc_rtc::gui::Pad2DConfig>
{
  static mc_rtc::gui::Pad2DConfig load(const mc_rtc::Configuration & config) { return {config}; }

  static mc_rtc::Configuration save(const mc_rtc::gui::Pad2DConfig & pad) { return pad.saveConfig(); }
};

} // namespace mc_rtc
