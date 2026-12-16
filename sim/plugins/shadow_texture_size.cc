// Draw the sun's shadows finely enough that a camera's photo of them shows no steps.
//
// Gazebo's Ogre 1 render engine (the one sim.sh uses in VMware) draws a directional
// light's shadows from three shadow maps split by distance from the camera, the
// nearest 1024 x 1024 by default and the others half that (gz-rendering 8,
// OgreRTShaderSystem::ApplyShadows). At that size the shadow of a gutter's lip on a
// white bottom came out with steps and rows of grey specks, which no real camera
// shows, and the model judged them silt (2026-12-15). The size can be set only
// through OgreRTShaderSystem::SetShadowTextureSize, which neither the SDF nor gz-sim
// reaches, so this system calls it in the server once the render engine is loaded.
//
// The engine is loaded from its own plugin file, a copy of the library this would
// link against; linking would give a second singleton that nothing renders with. So
// the functions are looked up in the copy that is loaded.
//
// 2048 is enough: the steps and specks are gone. 4096 slowed the simulation, with the
// drone's cameras on, to 0.59 of real time on a bench and 0.89-0.91 in flight; 2048 runs
// at 0.91-0.97 on the bench and 0.97-1.00 in flight, as 1024 does. And at 4096 the box
// spruce's shadow came out so sharp-edged that the model took it for a pile of debris,
// where at 2048 it called it a shadow. 8192 makes Gazebo abort on this virtual machine
// (the texture cannot be created).

#include <dlfcn.h>
#include <link.h>

#include <cstring>
#include <iostream>
#include <memory>
#include <string>

#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <sdf/Element.hh>

namespace wukong
{
/// Set Ogre 1's shadow texture size (the nearest of the three maps; the others are half).
class ShadowTextureSize : public gz::sim::System,
                          public gz::sim::ISystemConfigure,
                          public gz::sim::ISystemPreUpdate
{
public:
  void Configure(const gz::sim::Entity &, const std::shared_ptr<const sdf::Element> &sdf,
                 gz::sim::EntityComponentManager &, gz::sim::EventManager &) override
  {
    if (sdf && sdf->HasElement("size"))
      this->size = sdf->Get<unsigned int>("size");
  }

  void PreUpdate(const gz::sim::UpdateInfo &, gz::sim::EntityComponentManager &) override
  {
    // The engine is loaded when the first camera is: look about once a second.
    if (this->done || (this->steps++ % 250) != 0)
      return;
    std::string path = LoadedEngine();
    if (path.empty()) {
      if (this->steps > 250 * 600) {
        std::cout << "[wukong] no Ogre 1 render engine loaded in 10 minutes: shadow "
                     "texture size left as it is" << std::endl;
        this->done = true;
      }
      return;
    }
    this->done = true;
    void *lib = dlopen(path.c_str(), RTLD_NOW | RTLD_NOLOAD);
    if (lib == nullptr) {
      std::cout << "[wukong] shadow texture size not set: cannot open " << path << std::endl;
      return;
    }
    using InstanceFn = void *(*)();
    using SetSizeFn = bool (*)(void *, unsigned int);
    auto instance = reinterpret_cast<InstanceFn>(
        dlsym(lib, "_ZN2gz9rendering2v818OgreRTShaderSystem8InstanceEv"));
    auto setSize = reinterpret_cast<SetSizeFn>(
        dlsym(lib, "_ZN2gz9rendering2v818OgreRTShaderSystem20SetShadowTextureSizeEj"));
    if (instance != nullptr && setSize != nullptr) {
      // Applied by the render thread before its next frame (OgreRTShaderSystem::Update).
      bool ok = setSize(instance(), this->size);
      std::cout << "[wukong] shadow texture size " << this->size
                << (ok ? "" : ": refused, not a power of two") << std::endl;
    } else {
      std::cout << "[wukong] shadow texture size not set: " << path
                << " has no OgreRTShaderSystem" << std::endl;
    }
    dlclose(lib);
  }

private:
  /// The loaded Ogre 1 engine plugin of gz-rendering (not ogre2), or "".
  static std::string LoadedEngine()
  {
    std::string found;
    dl_iterate_phdr([](dl_phdr_info *info, size_t, void *data) -> int {
      const char *name = info->dlpi_name;
      if (name != nullptr && std::strstr(name, "gz-rendering") != nullptr &&
          std::strstr(name, "-ogre.so") != nullptr) {
        *static_cast<std::string *>(data) = name;
        return 1;
      }
      return 0;
    }, &found);
    return found;
  }

  unsigned int size = 2048;
  unsigned long steps = 0;
  bool done = false;
};
}  // namespace wukong

GZ_ADD_PLUGIN(wukong::ShadowTextureSize, gz::sim::System, gz::sim::ISystemConfigure,
              gz::sim::ISystemPreUpdate)
