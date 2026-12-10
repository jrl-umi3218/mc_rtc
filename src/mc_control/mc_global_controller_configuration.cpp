/*
 * Copyright 2015-2019 CNRS-UM LIRMM, CNRS-AIST JRL
 */

#include <mc_control/mc_global_controller.h>

#include <mc_observers/ObserverLoader.h>

#include <mc_rbdyn/RobotLoader.h>

#include <mc_rtc/ConfigurationHelpers.h>
#include <mc_rtc/io_utils.h>
#include <mc_rtc/path.h>

#include <filesystem>
namespace fs = std::filesystem;

/* Implementation file for mc_control::MCGlobalController::Configuration */

namespace mc_control
{

MCGlobalController::GlobalConfiguration::GlobalConfiguration(const std::string & conf,
                                                             std::shared_ptr<mc_rbdyn::RobotModule> rm,
                                                             bool conf_only)
{
  auto mergeVectors = [](const std::vector<std::string> & newVec, const std::vector<std::string> & prevVec)
  {
    auto vres = std::vector<std::string>{};
    vres.reserve(newVec.size() + prevVec.size());
    for(const auto & elem : newVec) { vres.push_back(elem); }
    for(const auto & elem : prevVec) { vres.push_back(elem); }
    return vres;
  };

  auto mergeConfig = [this, mergeVectors](const mc_rtc::Configuration & other)
  {
    config.load(other);
    if(other("ClearControllerModulePath", false)) { controller_module_paths.clear(); }
    controller_module_paths =
        mergeVectors(other("ControllerModulePaths", std::vector<std::string>()), controller_module_paths);

    if(other("ClearRobotModulePath", false)) { robot_module_paths.clear(); }
    robot_module_paths = mergeVectors(other("RobotModulePaths", std::vector<std::string>()), robot_module_paths);

    if(other("ClearObserverModulePath", false)) { observer_module_paths.clear(); }
    observer_module_paths =
        mergeVectors(other("ObserverModulePaths", std::vector<std::string>()), observer_module_paths);

    if(other("ClearGlobalPluginPath", false)) { global_plugin_paths.clear(); }
    global_plugin_paths = mergeVectors(other("GlobalPluginPaths", std::vector<std::string>()), global_plugin_paths);
  };

  if(!conf_only)
  {
    // Load default configuration file
    std::string globalPath(mc_rtc::CONF_PATH);
    if(fs::exists(globalPath))
    {
      mc_rtc::log::info("Loading default global configuration {}", globalPath);
      mergeConfig(globalPath);
    }

    // If the env MC_RTC_CONTROLLER_CONFIG is set, load these files as well (colon-separated list, applied from last to
    // first element - akin to PATH variable on Linux systems)
    const char * env_config = std::getenv("MC_RTC_CONTROLLER_CONFIG");
    if(env_config)
    {
      std::string envConfigStr(env_config);
      std::vector<std::string> paths;
      std::stringstream ss(envConfigStr);
      std::string pathStr;
      while(std::getline(ss, pathStr, ':'))
      {
        if(!pathStr.empty()) { paths.push_back(pathStr); }
      }
      std::reverse(paths.begin(), paths.end());
      for(const auto & path : paths)
      {
        fs::path envConfigPath(path);
        if(fs::exists(envConfigPath))
        {
          mc_rtc::log::info(
              "Loading additional global configuration from MC_RTC_CONTROLLER_CONFIG environment variable {}",
              envConfigPath.string());
          mergeConfig(envConfigPath.string());
        }
        else
        {
          mc_rtc::log::error_and_throw(
              "MC_RTC_CONTROLLER_CONFIG environment variable is set to \"{}\", but this file does not exist",
              envConfigPath.string());
        }
      }
    }

    if(config("LoadUserConfiguration", true))
    {
      fs::path config_path = mc_rtc::user_config_directory_path("mc_rtc.conf");
      // Load user's local configuration if it exists
      if(!fs::exists(config_path)) { config_path.replace_extension(".yaml"); }
      if(fs::exists(config_path))
      {
        mc_rtc::log::info("Loading additional global configuration {}", config_path.string());
        mergeConfig(config_path.string());
      }
    }
  }
  // Load extra configuration
  if(fs::exists(conf))
  {
    mc_rtc::log::info("Loading additional global configuration {}", conf);
    mergeConfig(conf);
  }
  else if(conf_only) { mc_rtc::log::error_and_throw("Required to load {} only but this is not available", conf); }

  ///////////////////////
  //  General options  //
  ///////////////////////
  config("VerboseLoader", verbose_loader);
  config("Timestep", timestep);

  //////////////
  //  Robots  //
  //////////////
  mc_rbdyn::RobotLoader::set_verbosity(verbose_loader);
  if(verbose_loader) { mc_rtc::log::info("RobotModulePaths: {}", mc_rtc::io::to_string(robot_module_paths)); }
  if(config("ClearRobotModulePath", false)) { mc_rbdyn::RobotLoader::clear(); }
  if(robot_module_paths.size())
  {
    try
    {
      mc_rbdyn::RobotLoader::update_robot_module_path(robot_module_paths);
    }
    catch(const mc_rtc::LoaderException & exc)
    {
      mc_rtc::log::error_and_throw("Failed to update robot module path(s)");
    }
  }
  if(rm) { main_robot_module = rm; }
  else
  {
    auto main_robot_params = [&]() -> std::vector<std::string>
    {
      auto main_robot_cfg = config.find("MainRobot");
      if(!main_robot_cfg) { return {"JVRC1"}; }
      if(main_robot_cfg->isArray()) { return main_robot_cfg->operator std::vector<std::string>(); }
      if(main_robot_cfg->isObject())
      {
        auto module_cfg = (*main_robot_cfg)("module");
        if(module_cfg.isArray()) { return module_cfg.operator std::vector<std::string>(); }
        return {module_cfg.operator std::string()};
      }
      return {main_robot_cfg->operator std::string()};
    }();
    if(!mc_rbdyn::RobotLoader::has_robot(main_robot_params[0]))
    {
      mc_rtc::log::error_and_throw("No loadable robot with module {}", main_robot_params[0]);
    }
    try
    {
      main_robot_module = mc_rbdyn::RobotLoader::get_robot_module(main_robot_params);
    }
    catch(const mc_rtc::LoaderException & exc)
    {
      mc_rtc::log::error_and_throw(
          "[mc_rtc::LoaderException] Failed to create [{}] to use as a main robot, exception: {}",
          mc_rtc::io::to_string(main_robot_params), exc.what());
    }
    catch(const std::exception & exc)
    {
      mc_rtc::log::error_and_throw("[std::exception] Failed to create [{}] to use as a main robot, exception: {}",
                                   mc_rtc::io::to_string(main_robot_params), exc.what());
    }
    catch(...)
    {
      mc_rtc::log::error_and_throw("[General exception] Failed to create [{}] to use as a main robot",
                                   mc_rtc::io::to_string(main_robot_params));
    }
  }
  main_robot_module->expand_stance();
  if(main_robot_module->ref_joint_order().empty()) { main_robot_module->make_default_ref_joint_order(); }

  /////////////////
  //  Observers  //
  /////////////////
  mc_observers::ObserverLoader::set_verbosity(verbose_loader);
  if(verbose_loader) { mc_rtc::log::info("ObserverModulePaths: {}", mc_rtc::io::to_string(observer_module_paths)); }
  if(config("ClearObserverModulePath", false)) { mc_observers::ObserverLoader::clear(); }
  if(!observer_module_paths.empty())
  {
    try
    {
      mc_observers::ObserverLoader::update_module_path(observer_module_paths);
    }
    catch(const mc_rtc::LoaderException & exc)
    {
      mc_rtc::log::error_and_throw("Failed to update observer module path(s)");
    }
  }

  ///////////////
  //  Plugins  //
  ///////////////
  if(verbose_loader) { mc_rtc::log::info("GlobalPluginPaths: {}", mc_rtc::io::to_string(global_plugin_paths)); }
  if(!config("ClearGlobalPluginPath", false))
  {
    global_plugin_paths.insert(global_plugin_paths.end(), mc_rtc::MC_PLUGINS_INSTALL_PREFIX);
  }
  mc_rtc::log::info("GlobalPluginPaths: {}", mc_rtc::io::to_string(global_plugin_paths));
  for(const auto & p : global_plugin_paths)
  {
    auto autoload_path = fs::path(p) / "autoload";
    if(fs::exists(autoload_path) && fs::is_directory(autoload_path))
    {
      std::vector<fs::path> drange;
      for(const auto & entry : fs::directory_iterator(autoload_path)) { drange.push_back(entry.path()); }
      for(const auto & p : drange)
      {
        std::ifstream ifs(p.string());
        std::stringstream ss;
        ss << ifs.rdbuf();
        auto plugin = [&ss]()
        {
          auto out = ss.str();
          out.erase(std::find_if(out.rbegin(), out.rend(), [](unsigned char ch) { return !std::isspace(ch); }).base(),
                    out.end());
          return out;
        }();
        if(std::find(global_plugins.begin(), global_plugins.end(), plugin) == global_plugins.end())
        {
          global_plugins.push_back(plugin);
          global_plugins_autoload.push_back(global_plugins.back());
        }
      }
    }
  }
  std::vector<std::string> plugins = mc_rtc::fromVectorOrElement<std::string>(config, "Plugins", {});
  for(const auto & p : plugins)
  {
    if(std::find(global_plugins.begin(), global_plugins.end(), p) == global_plugins.end())
    {
      global_plugins.push_back(p);
    }
  }

  ///////////////////
  //  Controllers  //
  ///////////////////
  if(verbose_loader) { mc_rtc::log::info("ControllerModulePaths: {}", mc_rtc::io::to_string(controller_module_paths)); }
  if(!config("ClearControllerModulePath", false))
  {
    controller_module_paths.insert(controller_module_paths.end(), mc_rtc::MC_CONTROLLER_INSTALL_PREFIX);
  }
  enabled_controllers = mc_rtc::fromVectorOrElement<std::string>(config, "Enabled", {});
  if(enabled_controllers.size()) { initial_controller = enabled_controllers[0]; }
  else
  {
    mc_rtc::log::error_and_throw("Enabled entry in mc_rtc must contain at least one controller name");
  }
  config("Default", initial_controller);
  config("IncludeHalfSitController", include_halfsit_controller);

  ////////////////////
  // Initialization //
  ////////////////////
  config("InitAttitudeFromSensor", init_attitude_from_sensor);
  config("InitAttitudeSensor", init_attitude_sensor);

  ///////////////
  //  Logging  //
  ///////////////
  config("Log", enable_log);
  {
    std::string log_policy_str = "non-threaded";
    config("LogPolicy", log_policy_str);
    if(log_policy_str == "threaded") { log_policy = mc_rtc::Logger::Policy::THREADED; }
    else if(log_policy_str == "non-threaded") { log_policy = mc_rtc::Logger::Policy::NON_THREADED; }
    else
    {
      mc_rtc::log::warning("Unrecognized LogPolicy entry, will default to non-threaded");
      log_policy = mc_rtc::Logger::Policy::NON_THREADED;
    }
  }
  log_directory = fs::temp_directory_path().string();
  {
    std::string v = "";
    config("LogDirectory", v);
    if(v.size()) { log_directory = v; }
  }
  config("LogTemplate", log_template);

  /////////////////////////
  //  GUI server options //
  /////////////////////////
  if(auto gui_config = config.find("GUIServer"))
  {
    enable_gui_server = (*gui_config)("Enable", false);
    gui_server_configuration.load(*gui_config);
  }
  else
  {
    enable_gui_server = false;
  }
}

namespace
{

fs::path conf_or_yaml(fs::path in)
{
  if(fs::exists(in)) { return in; }
  in.replace_extension(".yaml");
  if(fs::exists(in)) { return in; }
  in.replace_extension(".yml");
  return in;
}

/** Load a single configuration */
inline void load_config(const std::string & desc,
                        const std::string name,
                        const std::vector<std::string> & search_path,
                        const fs::path & user_path,
                        std::unordered_map<std::string, mc_rtc::Configuration> & configs,
                        const mc_rtc::Configuration & default_config = {},
                        const std::initializer_list<const char *> & filter = {},
                        const fs::path & search_path_suffix = fs::path("etc"))
{
  mc_rtc::Configuration c;
  c.load(default_config);
  for(const auto & k : filter) { c.remove(k); }

  // Reverse search path
  for(auto it = search_path.rbegin(); it != search_path.rend(); ++it)
  {
    const auto & p = *it;
    fs::path global = conf_or_yaml(fs::path(p) / search_path_suffix / (name + ".conf"));
    if(fs::exists(global))
    {
      mc_rtc::log::info("Loading additional {} configuration: {}", desc, global.string());
      c.load(global.string());
    }
  }

  // FIXME: there should be a way to ignore this user configuration
  fs::path local = conf_or_yaml(user_path / (name + ".conf"));
  if(fs::exists(local))
  {
    mc_rtc::log::info("Loading additional {} configuration: {}", desc, local.string());
    c.load(local.string());
  }
  configs[name] = c;
}

/** Load configurations */
inline void load_configs(const std::string & desc,
                         const std::vector<std::string> & names,
                         const std::vector<std::string> & search_path,
                         const fs::path & user_path,
                         std::unordered_map<std::string, mc_rtc::Configuration> & configs,
                         const mc_rtc::Configuration & default_config = {},
                         const std::initializer_list<const char *> & filter = {})
{
  for(const auto & name : names) { load_config(desc, name, search_path, user_path, configs, default_config, filter); }
}

} // namespace

void MCGlobalController::GlobalConfiguration::load_controllers_configs()
{
  controllers_configs.clear();
  const auto user_path = mc_rtc::user_config_directory_path("controllers");
  for(const auto & name : enabled_controllers)
  {
    load_config("controller", name, controller_module_paths, user_path, controllers_configs, config, {"Plugins"});
    const auto separator = name.find('#');
    if(separator == std::string::npos) { continue; }
    const auto qualified_name = name.substr(separator + 1);
    const auto dot = qualified_name.rfind('.');
    if(dot == std::string::npos || dot + 1 >= qualified_name.size()) { continue; }
    const auto canonical_name = qualified_name.substr(dot + 1);
    std::unordered_map<std::string, mc_rtc::Configuration> canonical_configs;
    load_config("controller", canonical_name, controller_module_paths, user_path, canonical_configs, config,
                {"Plugins"});
    auto canonical_it = canonical_configs.find(canonical_name);
    auto runtime_it = controllers_configs.find(name);
    if(canonical_it == canonical_configs.end() || runtime_it == controllers_configs.end()) { continue; }
    auto canonical_config = std::move(canonical_it->second);
    canonical_config.load(runtime_it->second);
    controllers_configs[name] = std::move(canonical_config);
  }
}

void MCGlobalController::GlobalConfiguration::load_plugin_configs()
{ load_controller_plugin_configs("", global_plugins); }

void MCGlobalController::GlobalConfiguration::load_controller_plugin_configs(const std::string & controller,
                                                                             const std::vector<std::string> & plugins)
{
  fs::path user_config = mc_rtc::user_config_directory_path();
  for(const auto & plugin : plugins)
  {
    auto plugin_c = global_plugin_configs.find(plugin);
    if(plugin_c == global_plugin_configs.end())
    {
      // Global configuration for this plugin has not been loaded yet
      load_config("plugin", plugin, global_plugin_paths, user_config / "plugins", global_plugin_configs);
      plugin_c = global_plugin_configs.find(plugin);
      assert(plugin_c != global_plugin_configs.end());
    }
    if(controller.empty()) { continue; }
    load_config("plugin", plugin, controller_module_paths, user_config / "controllers" / controller / "plugins",
                global_plugin_configs, plugin_c->second, {}, fs::path("etc") / controller / "plugins");
  }
}

bool MCGlobalController::GlobalConfiguration::enabled(const std::string & ctrl)
{ return std::find(enabled_controllers.begin(), enabled_controllers.end(), ctrl) != enabled_controllers.end(); }

} // namespace mc_control
