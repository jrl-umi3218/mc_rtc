/*
 * Copyright 2015-2026 CNRS-UM LIRMM, CNRS-AIST JRL
 */

#pragma once

#include <mc_rtc/gui/details/traits.h>
#include <mc_rtc/gui/elements.h>
#include <mc_rtc/gui/types.h>

#include <functional>
#include <optional>
#include <type_traits>

namespace mc_rtc::gui
{

namespace details
{

/** Pad2D should display a 2D pad (a disk or a rectangle) with a point the user can drag
 *
 * The client draws x to the right and y upwards, and sends the new point (Eigen::Vector2d) to the server.
 *
 * \tparam GetT Returns the current point (Eigen::Vector2d or anything convertible to it)
 *
 * \tparam SetT Called with the point (Eigen::Vector2d) chosen by the user; nullptr for a read-only pad
 *
 * \tparam RangeT Either a Pad2DRange or a callable returning one, called at every update (the pad can resize)
 *
 * \tparam ActualT Returns the actual point (Eigen::Vector2d, or std::optional<Eigen::Vector2d> to show none), e.g. the
 * measured position following the target, which the client shows as a dashed circle; nullptr for none
 *
 * With Pad2DConfig::slider, the client also shows a vertical slider whose value comes from slider_get and is sent back
 * to slider_set (a number, while the pad sends [x, y])
 */
template<typename GetT, typename SetT, typename RangeT, typename ActualT = std::nullptr_t>
struct Pad2DImpl : public CommonInputImpl<GetT, SetT>
{
  static constexpr auto type = Elements::Pad2D;

  Pad2DImpl(const std::string & name,
            const Pad2DConfig & config,
            RangeT range,
            GetT get_fn,
            SetT set_fn,
            ActualT actual_fn = nullptr,
            std::function<double()> slider_get = {},
            std::function<void(double)> slider_set = {})
  : CommonInputImpl<GetT, SetT>(name, get_fn, set_fn), config_(config), range_(range), actual_(actual_fn),
    sliderGet_(slider_get), sliderSet_(slider_set)
  {
    if(config_.slider && !sliderGet_)
    {
      mc_rtc::log::error_and_throw("Pad2D {}: the configuration has a slider but no slider getter", name);
    }
  }

  /** Invalid element */
  Pad2DImpl() {}

  static constexpr size_t write_size()
  { return CommonInputImpl<GetT, SetT>::write_size() + Pad2DRange::write_size() + 1 + Pad2DConfig::write_size() + 2; }

  void write(mc_rtc::MessagePackBuilder & writer)
  {
    CommonInputImpl<GetT, SetT>::write(writer);
    range().write(writer);
    // True for read-only
    writer.write(std::is_same_v<SetT, std::nullptr_t>);
    config_.write(writer);
    // Actual point: [x, y], or an empty array for none
    std::optional<Eigen::Vector2d> actual;
    if constexpr(!std::is_same_v<ActualT, std::nullptr_t>) { actual = actual_(); }
    if(actual) { writer.write(*actual); }
    else
    {
      writer.start_array(0);
      writer.finish_array();
    }
    // Slider value, or an empty array for none
    if(config_.slider && sliderGet_) { writer.write(sliderGet_()); }
    else
    {
      writer.start_array(0);
      writer.finish_array();
    }
  }

  /** A number sets the slider, [x, y] the point */
  bool handleRequest(const mc_rtc::Configuration & data)
  {
    if(data.isNumeric())
    {
      if(!sliderSet_) { return false; }
      sliderSet_(static_cast<double>(data));
      return true;
    }
    if constexpr(std::is_same_v<SetT, std::nullptr_t>) { return false; }
    else
    {
      return CommonInputImpl<GetT, SetT>::handleRequest(data);
    }
  }

private:
  Pad2DConfig config_;
  RangeT range_;
  ActualT actual_;
  std::function<double()> sliderGet_;
  std::function<void(double)> sliderSet_;

  Pad2DRange range()
  {
    if constexpr(std::is_invocable_v<RangeT>) { return range_(); }
    else
    {
      return range_;
    }
  }
};

} // namespace details

/** A 2D pad with a fixed or changing range
 *
 * \param name Name of the element
 *
 * \param config Shape, edge labels and behaviour of the pad
 *
 * \param range A Pad2DRange, or a callable returning one (evaluated at every update)
 *
 * \param get_fn Returns the current point
 *
 * \param set_fn Called with the point chosen by the user (Eigen::Vector2d)
 *
 * Example: a disk whose radius follows a variable, with the point stored in an Eigen::Vector2d
 *
 * \code{.cpp}
 * gui.addElement({"Teleop"},
 *                mc_rtc::gui::Pad2D("Target", {}, [this]() { return mc_rtc::gui::Pad2DRange(radius_); },
 *                                   [this]() { return target_; },
 *                                   [this](const Eigen::Vector2d & p) { target_ = p; }));
 * \endcode
 */
template<typename RangeT, typename GetT, typename SetT>
auto Pad2D(const std::string & name, const Pad2DConfig & config, RangeT range, GetT get_fn, SetT set_fn)
{
  static_assert(std::is_invocable_v<GetT>, "Pad2D: get_fn must be callable without arguments");
  if constexpr(std::is_invocable_v<RangeT>)
  {
    return details::Pad2DImpl<GetT, SetT, RangeT>(name, config, range, get_fn, set_fn);
  }
  else
  {
    return details::Pad2DImpl<GetT, SetT, Pad2DRange>(name, config, Pad2DRange(range), get_fn, set_fn);
  }
}

/** A 2D pad with a vertical slider on its right (Pad2DConfig::slider: label, min and max)
 *
 * \param actual_fn As above, or nullptr for no actual point
 *
 * \param slider_get Returns the slider value
 *
 * \param slider_set Called with the value chosen by the user; empty for a read-only slider
 *
 * Example: x/y on the pad and the height on the slider
 *
 * \code{.cpp}
 * mc_rtc::gui::Pad2DConfig config;
 * config.slider = mc_rtc::gui::Pad2DSliderConfig("Height", 0.0, 0.5);
 * gui.addElement({"Teleop"},
 *                mc_rtc::gui::Pad2D("Target", config, 0.1, [this]() { return target_.head<2>().eval(); },
 *                                   [this](const Eigen::Vector2d & p) { target_.head<2>() = p; }, nullptr,
 *                                   [this]() { return target_.z(); }, [this](double z) { target_.z() = z; }));
 * \endcode
 */
template<typename RangeT, typename GetT, typename SetT, typename ActualT>
auto Pad2D(const std::string & name,
           const Pad2DConfig & config,
           RangeT range,
           GetT get_fn,
           SetT set_fn,
           ActualT actual_fn,
           std::function<double()> slider_get,
           std::function<void(double)> slider_set)
{
  static_assert(std::is_invocable_v<GetT>, "Pad2D: get_fn must be callable without arguments");
  static_assert(std::is_same_v<ActualT, std::nullptr_t> || std::is_invocable_v<ActualT>,
                "Pad2D: actual_fn must be callable without arguments (or nullptr)");
  if constexpr(std::is_invocable_v<RangeT>)
  {
    return details::Pad2DImpl<GetT, SetT, RangeT, ActualT>(name, config, range, get_fn, set_fn, actual_fn, slider_get,
                                                           slider_set);
  }
  else
  {
    return details::Pad2DImpl<GetT, SetT, Pad2DRange, ActualT>(name, config, Pad2DRange(range), get_fn, set_fn,
                                                               actual_fn, slider_get, slider_set);
  }
}

/** A 2D pad that also shows an actual point as a dashed circle
 *
 * \param actual_fn Returns the actual point (Eigen::Vector2d, or std::optional<Eigen::Vector2d> to show none), e.g.
 * where the robot is while it moves towards the point set on the pad
 *
 * Example: a target and the measured position on the same pad
 *
 * \code{.cpp}
 * gui.addElement({"Teleop"},
 *                mc_rtc::gui::Pad2D("Target", {}, 0.1, [this]() { return target_; },
 *                                   [this](const Eigen::Vector2d & p) { target_ = p; },
 *                                   [this]() { return measured_; }));
 * \endcode
 */
template<typename RangeT, typename GetT, typename SetT, typename ActualT>
auto Pad2D(const std::string & name,
           const Pad2DConfig & config,
           RangeT range,
           GetT get_fn,
           SetT set_fn,
           ActualT actual_fn)
{ return Pad2D(name, config, range, get_fn, set_fn, actual_fn, {}, {}); }

/** A read-only 2D pad (the point is displayed, the user cannot move it) */
template<typename RangeT, typename GetT>
auto Pad2D(const std::string & name, const Pad2DConfig & config, RangeT range, GetT get_fn)
{ return Pad2D(name, config, range, get_fn, nullptr); }

/** A 2D pad editing an Eigen::Vector2d variable */
template<typename RangeT>
auto Pad2D(const std::string & name, const Pad2DConfig & config, RangeT range, Eigen::Vector2d & value)
{ return Pad2D(name, config, range, details::read(value), details::write(value)); }

} // namespace mc_rtc::gui
