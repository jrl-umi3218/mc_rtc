/*
 * Copyright 2015-2026 CNRS-UM LIRMM, CNRS-AIST JRL
 */

#include <mc_control/ControllerClient.h>
#include <mc_control/ControllerServer.h>
#include <mc_rtc/gui.h>

#include <boost/test/unit_test.hpp>

#include <map>

using namespace mc_rtc::gui;

namespace
{

struct Seen
{
  Eigen::Vector2d data;
  Pad2DRange range;
  bool ro;
  Pad2DConfig config;
  std::optional<Eigen::Vector2d> actual;
  std::optional<double> slider;
  mc_control::ElementId id;
};

/** In-process client that records the Pad2D elements it receives */
struct Pad2DClient : public mc_control::ControllerClient
{
  using ControllerClient::ControllerClient;
  std::map<std::string, Seen> seen;

  void pad2d(const mc_control::ElementId & id,
             const Eigen::Vector2d & data,
             const Pad2DRange & range,
             bool ro,
             const Pad2DConfig & config,
             const std::optional<Eigen::Vector2d> & actual,
             const std::optional<double> & slider) override
  { seen[id.name] = {data, range, ro, config, actual, slider, id}; }

  void step()
  {
    std::vector<char> buffer(1024);
    auto t = std::chrono::system_clock::now();
    run(buffer, t);
  }
};

mc_control::ControllerServerConfiguration inProcessConfig()
{
  mc_control::ControllerServerConfiguration cfg;
  cfg.ipc_socket = std::nullopt;
  cfg.tcp_config = std::nullopt;
  cfg.timestep = 0.0; // publish at every call
  return cfg;
}

} // namespace

BOOST_AUTO_TEST_CASE(TestPad2DRange)
{
  BOOST_REQUIRE(Pad2DRange(0.5) == Pad2DRange(-0.5, 0.5, -0.5, 0.5));
  BOOST_REQUIRE(Pad2DRange() == Pad2DRange(1.0));
  // Number, array or object
  BOOST_REQUIRE(Pad2DRange(mc_rtc::Configuration::fromYAMLData("{range: 0.3}")("range")) == Pad2DRange(0.3));
  BOOST_REQUIRE(Pad2DRange(mc_rtc::Configuration::fromYAMLData("[0, 2, -1, 3]")) == Pad2DRange(0, 2, -1, 3));
  BOOST_REQUIRE(Pad2DRange(mc_rtc::Configuration::fromYAMLData("{xMin: -2, yMax: 4}")) == Pad2DRange(-2, 1, -1, 4));
  BOOST_REQUIRE_THROW(Pad2DRange(mc_rtc::Configuration::fromYAMLData("[0, 1, 2]")), std::exception);
  // Save and load
  Pad2DRange r(-0.1, 0.2, -0.3, 0.4);
  BOOST_REQUIRE(Pad2DRange(r.saveConfig()) == r);
}

BOOST_AUTO_TEST_CASE(TestPad2DConfig)
{
  Pad2DConfig def;
  BOOST_REQUIRE(def.shape == Pad2DConfig::Shape::Disk);
  BOOST_REQUIRE(def.clamp && def.continuous);
  BOOST_REQUIRE(!def.view);
  BOOST_REQUIRE(!Pad2DConfig(def.saveConfig()).view);
  // The view is a range: number, array or object
  Pad2DConfig viewed = mc_rtc::Configuration::fromYAMLData("{view: [-2, 2, -1, 1]}");
  BOOST_REQUIRE(viewed.view && *viewed.view == Pad2DRange(-2, 2, -1, 1));
  BOOST_REQUIRE(Pad2DConfig(viewed.saveConfig()).view == viewed.view);
  // Value display and slider
  BOOST_REQUIRE(def.showValue && !def.slider);
  Pad2DConfig slid =
      mc_rtc::Configuration::fromYAMLData("{showValue: false, slider: {label: Stretch, min: 30, max: 130}}");
  BOOST_REQUIRE(!slid.showValue && slid.slider && *slid.slider == Pad2DSliderConfig("Stretch", 30, 130));
  Pad2DConfig slidBack = mc_rtc::Configuration(slid.saveConfig());
  BOOST_REQUIRE(!slidBack.showValue && slidBack.slider == slid.slider);
  BOOST_REQUIRE_THROW(Pad2DConfig(mc_rtc::Configuration::fromYAMLData("{slider: {min: 2, max: 1}}")), std::exception);
  Pad2DConfig rect = mc_rtc::Configuration::fromYAMLData(
      "{shape: rectangle, clamp: false, continuous: false, xMaxLabel: '+x', color: [1, 0, 0, 1]}");
  BOOST_REQUIRE(rect.shape == Pad2DConfig::Shape::Rectangle);
  BOOST_REQUIRE(!rect.clamp && !rect.continuous);
  BOOST_REQUIRE(rect.xMaxLabel == "+x" && rect.xMinLabel.empty());
  BOOST_REQUIRE(rect.color == Color(1, 0, 0));
  BOOST_REQUIRE_THROW(Pad2DConfig(mc_rtc::Configuration::fromYAMLData("{shape: triangle}")), std::exception);
  BOOST_REQUIRE_THROW(Pad2DConfig(mc_rtc::Configuration::fromYAMLData("{color: [1, 0, 0]}")), std::exception);
  BOOST_REQUIRE(Pad2DConfig(mc_rtc::Configuration::fromYAMLData("{color: red}")).color == Color::Red);
  Pad2DConfig back = mc_rtc::Configuration(rect.saveConfig());
  BOOST_REQUIRE(back.shape == rect.shape && back.xMaxLabel == "+x" && !back.clamp && !back.continuous
                && back.color == rect.color);
}

BOOST_AUTO_TEST_CASE(TestPad2DRoundTrip)
{
  mc_control::ControllerServer server(0.005, inProcessConfig());
  StateBuilder gui;

  double radius = 0.2;
  Eigen::Vector2d target{0.05, -0.1};
  Eigen::Vector2d plain{0.5, 0.5};
  Pad2DConfig disk;
  disk.xMinLabel = "left";
  disk.xMaxLabel = "right";
  disk.yMinLabel = "down";
  disk.yMaxLabel = "up";
  disk.continuous = false;
  disk.color = Color(0.1, 0.2, 0.3, 0.4);
  disk.view = Pad2DRange(0.5);
  Pad2DConfig rect;
  rect.shape = Pad2DConfig::Shape::Rectangle;

  gui.addElement({"Pad", "Test"},
                 Pad2D(
                     "Dynamic", disk, [&]() { return Pad2DRange(radius); }, [&]() { return target; },
                     [&](const Eigen::Vector2d & p) { target = p; }),
                 Pad2D("Variable", rect, Pad2DRange(0.0, 2.0, -1.0, 3.0), plain),
                 Pad2D("ReadOnly", {}, 1.5, []() -> Eigen::Vector2d { return {1.0, -1.0}; }));
  // Target and actual point on the same pad; the actual point can be absent
  Eigen::Vector2d measured{0.2, 0.3};
  bool hasMeasured = false;
  gui.addElement({"Pad", "Test"},
                 Pad2D(
                     "WithActual", {}, 1.0, [&]() { return target; }, [&](const Eigen::Vector2d & p) { target = p; },
                     [&]() { return measured; }),
                 Pad2D(
                     "MaybeActual", {}, 1.0, [&]() { return target; }, [&](const Eigen::Vector2d & p) { target = p; },
                     [&]() -> std::optional<Eigen::Vector2d>
                     {
                       if(hasMeasured) { return measured; }
                       return std::nullopt;
                     }));

  Pad2DClient client(server, gui);
  server.publish(gui);
  client.step();

  // Pad with a slider (z); a slider in the configuration needs a getter
  Eigen::Vector3d target3{0.1, 0.2, 0.3};
  Pad2DConfig withSlider;
  withSlider.showValue = false;
  withSlider.slider = Pad2DSliderConfig("Height", 0.0, 1.0);
  gui.addElement({"Pad", "Test"},
                 Pad2D(
                     "WithSlider", withSlider, 1.0, [&]() -> Eigen::Vector2d { return target3.head<2>(); },
                     [&](const Eigen::Vector2d & p) { target3.head<2>() = p; }, nullptr, [&]() { return target3.z(); },
                     [&](double z) { target3.z() = z; }));
  BOOST_REQUIRE_THROW(Pad2D("NoGetter", withSlider, 1.0, [&]() { return target; }, nullptr, nullptr, {}, {}),
                      std::exception);
  server.publish(gui);
  client.step();
  BOOST_REQUIRE_EQUAL(client.seen.size(), 6);
  {
    const auto & w = client.seen.at("WithSlider");
    BOOST_REQUIRE(w.slider && std::abs(*w.slider - 0.3) < 1e-12);
    BOOST_REQUIRE(!w.config.showValue && w.config.slider && w.config.slider->label == "Height");
    BOOST_REQUIRE(!w.actual);
    BOOST_REQUIRE(!client.seen.at("Dynamic").slider);
    // A number sets the slider, [x, y] the point
    client.send_request(w.id, 0.75);
    BOOST_REQUIRE(std::abs(target3.z() - 0.75) < 1e-12 && target3.head<2>().isApprox(Eigen::Vector2d(0.1, 0.2)));
    client.send_request(w.id, Eigen::Vector2d(-0.3, 0.4));
    BOOST_REQUIRE(target3.isApprox(Eigen::Vector3d(-0.3, 0.4, 0.75)));
    // No slider: a number is refused, the point unchanged
    Eigen::Vector2d before = target;
    client.send_request(client.seen.at("Dynamic").id, 0.5);
    BOOST_REQUIRE(target.isApprox(before));
  }
  gui.removeElement({"Pad", "Test"}, "WithSlider");
  client.seen.erase("WithSlider");
  server.publish(gui);
  client.step();
  BOOST_REQUIRE_EQUAL(client.seen.size(), 5);
  BOOST_REQUIRE(!client.seen.at("Dynamic").actual && !client.seen.at("Variable").actual
                && !client.seen.at("ReadOnly").actual);
  BOOST_REQUIRE(client.seen.at("WithActual").actual && client.seen.at("WithActual").actual->isApprox(measured));
  BOOST_REQUIRE(!client.seen.at("MaybeActual").actual);
  {
    const auto & t = client.seen.at("Dynamic");
    BOOST_REQUIRE(t.data.isApprox(Eigen::Vector2d(0.05, -0.1)));
    BOOST_REQUIRE(t.range == Pad2DRange(0.2));
    BOOST_REQUIRE(!t.ro);
    BOOST_REQUIRE(t.config.shape == Pad2DConfig::Shape::Disk);
    BOOST_REQUIRE(t.config.xMinLabel == "left" && t.config.xMaxLabel == "right");
    BOOST_REQUIRE(t.config.yMinLabel == "down" && t.config.yMaxLabel == "up");
    BOOST_REQUIRE(!t.config.continuous && t.config.clamp);
    BOOST_REQUIRE(t.config.color == Color(0.1, 0.2, 0.3, 0.4));
    BOOST_REQUIRE(t.config.view && *t.config.view == Pad2DRange(0.5));
    BOOST_REQUIRE((t.id.category == std::vector<std::string>{"Pad", "Test"}));
  }
  {
    const auto & p = client.seen.at("Variable");
    BOOST_REQUIRE(p.config.shape == Pad2DConfig::Shape::Rectangle);
    BOOST_REQUIRE(p.range == Pad2DRange(0.0, 2.0, -1.0, 3.0));
    BOOST_REQUIRE(p.data.isApprox(plain));
    BOOST_REQUIRE(!p.config.view);
    BOOST_REQUIRE(!p.ro);
  }
  {
    const auto & r = client.seen.at("ReadOnly");
    BOOST_REQUIRE(r.ro);
    BOOST_REQUIRE(r.range == Pad2DRange(1.5));
    BOOST_REQUIRE(r.data.isApprox(Eigen::Vector2d(1.0, -1.0)));
  }

  // Requests from the client reach the setters
  client.send_request(client.seen.at("Dynamic").id, Eigen::Vector2d(-0.12, 0.07));
  BOOST_REQUIRE(target.isApprox(Eigen::Vector2d(-0.12, 0.07)));
  client.send_request(client.seen.at("Variable").id, Eigen::Vector2d(1.5, 2.5));
  BOOST_REQUIRE(plain.isApprox(Eigen::Vector2d(1.5, 2.5)));

  // The range follows its callable at every update
  radius = 0.35;
  server.publish(gui);
  client.step();
  BOOST_REQUIRE(client.seen.at("Dynamic").range == Pad2DRange(0.35));
  BOOST_REQUIRE(client.seen.at("Dynamic").data.isApprox(Eigen::Vector2d(-0.12, 0.07)));

  // The actual point follows its callable
  measured = {-0.4, 0.1};
  hasMeasured = true;
  server.publish(gui);
  client.step();
  BOOST_REQUIRE(client.seen.at("WithActual").actual->isApprox(measured));
  BOOST_REQUIRE(client.seen.at("MaybeActual").actual && client.seen.at("MaybeActual").actual->isApprox(measured));
  BOOST_REQUIRE(client.seen.at("WithActual").data.isApprox(Eigen::Vector2d(-0.12, 0.07)));
}
