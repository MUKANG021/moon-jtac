// Copyright (c) 2026, swh
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// 打印 pluginlib 对指定插件类的实际解析结果，并加载实例后检查真正映射的
// 共享库。用于合包验收，不能只看“加载成功”或包前缀。
//
// 用法：
//   plugin_origin_probe <class> [expect_package] [expect_library_file]
//                       [expect_manifest_suffix]
//
// expect_library_file 是解析后的共享库文件名，例如
// libjtac_legacy_admittance_ros.so。expect_* 为空时只打印；非空时任何
// 不一致都返回非零。

#include <dlfcn.h>

#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <typeinfo>

#include "controller_interface/chainable_controller_interface.hpp"
#include "pluginlib/class_loader.hpp"

namespace
{
std::string basename(const std::string & path)
{
  const auto slash = path.find_last_of('/');
  return slash == std::string::npos ? path : path.substr(slash + 1);
}

bool maps_library(const std::string & library_file)
{
  std::ifstream maps("/proc/self/maps");
  std::string line;
  while (std::getline(maps, line)) {
    if (line.find(library_file) != std::string::npos) {
      std::cout << "maps_match=" << line << "\n";
      return true;
    }
  }
  return false;
}
}  // namespace

int main(int argc, char ** argv)
{
  const std::string class_name =
    argc > 1 ? argv[1] : "admittance_controller/AdmittanceController";
  const std::string expect_package = argc > 2 ? argv[2] : "";
  const std::string expect_library_file = argc > 3 ? argv[3] : "";
  const std::string expect_manifest = argc > 4 ? argv[4] : "";

  int failures = 0;
  try {
    pluginlib::ClassLoader<controller_interface::ChainableControllerInterface> loader(
      "controller_interface",
      "controller_interface::ChainableControllerInterface");

    std::cout << "class=" << class_name << "\n";
    for (const auto & xml : loader.getPluginXmlPaths()) {
      std::cout << "xml_path=" << xml << "\n";
    }

    const std::string manifest = loader.getPluginManifestPath(class_name);
    const std::string package = loader.getClassPackage(class_name);
    const std::string library = loader.getClassLibraryPath(class_name);
    std::cout << "manifest=" << manifest << "\n";
    std::cout << "package=" << package << "\n";
    std::cout << "library=" << library << "\n";

    if (!expect_package.empty() && package != expect_package) {
      std::cerr << "FAIL package: got " << package << ", expected "
                << expect_package << "\n";
      ++failures;
    }
    if (!expect_library_file.empty() && basename(library) != expect_library_file) {
      std::cerr << "FAIL library: got " << library << ", expected file "
                << expect_library_file << "\n";
      ++failures;
    }
    if (!expect_manifest.empty() &&
      manifest.find(expect_manifest) == std::string::npos)
    {
      std::cerr << "FAIL manifest: " << manifest << " does not contain "
                << expect_manifest << "\n";
      ++failures;
    }

    std::unique_ptr<controller_interface::ChainableControllerInterface> instance(
      loader.createUnmanagedInstance(class_name));
    const std::type_info & type = typeid(*instance);
    Dl_info info{};
    if (dladdr(static_cast<const void *>(&type), &info) == 0 ||
      info.dli_fname == nullptr)
    {
      std::cerr << "FAIL dladdr: cannot resolve loaded plugin object\n";
      ++failures;
    } else {
      const std::string loaded = basename(info.dli_fname);
      std::cout << "loaded_object=" << info.dli_fname << "\n";
      if (!expect_library_file.empty() && loaded != expect_library_file) {
        std::cerr << "FAIL loaded object: " << loaded << ", expected "
                  << expect_library_file << "\n";
        ++failures;
      }
    }

    if (!expect_library_file.empty() && !maps_library(expect_library_file)) {
      std::cerr << "FAIL maps: " << expect_library_file
                << " is not mapped in this process\n";
      ++failures;
    }
  } catch (const std::exception & ex) {
    std::cerr << "FAIL exception: " << ex.what() << "\n";
    return 2;
  }

  std::cout << (failures == 0 ? "origin_check=PASS\n" : "origin_check=FAIL\n");
  return failures == 0 ? 0 : 1;
}
