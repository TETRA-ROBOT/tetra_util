// 설치된 opennav_docking 판으로 후진 도킹 보정(backward_projection.hpp)이 필요한지 정한다 (test/test_backward_fix_version.cpp).
//
// 보정은 도킹 서버의 버그를 메우는 것이라, 고쳐진 판에서 켜면 거꾸로 작용한다: 언도킹 때 충전기를 등진 로봇이 충전기 쪽으로 돌려고
// 한다 (실기 M 2026-12-28 아침, 1.3.14: 나오면서 약 130 도 돌고 905. 끄고 나서는 곧게 나옴).
// 판 경계는 Nav2 공개 소스의 docking_server.cpp 를 판마다 비교해 확인했다: 1.3.10·1.3.11 은 버그가 있고 1.3.12 에서 투영 순서와
// 언도킹 방향이 둘 다 고쳐졌다. 로봇마다 apt 판이 달라 YAML 에 켬·끔을 적어 두면 어느 한쪽이 틀린다.
#pragma once

#include <array>
#include <cstdio>
#include <optional>
#include <string>

namespace tetra_docking
{

using PackageVersion = std::array<int, 3>;

/** 후진 도킹이 고쳐진 첫 판 */
constexpr PackageVersion kBackwardFixedVersion{1, 3, 12};

/** @param text "1.3.14" 모양 @returns 읽지 못하면 비어 있음 */
inline std::optional<PackageVersion> parsePackageVersion(const std::string & text)
{
  PackageVersion version{0, 0, 0};
  if (std::sscanf(text.c_str(), " %d.%d.%d", &version[0], &version[1], &version[2]) != 3) {
    return std::nullopt;
  }
  return version;
}

/** @param xml package.xml 내용 @returns <version> 값. <?xml version="1.0"?> 은 태그가 아니라 걸리지 않는다 */
inline std::optional<PackageVersion> versionFromPackageXml(const std::string & xml)
{
  const std::size_t tag = xml.find("<version");
  if (tag == std::string::npos) {
    return std::nullopt;
  }
  const std::size_t open = xml.find('>', tag);
  if (open == std::string::npos) {
    return std::nullopt;
  }
  return parsePackageVersion(xml.substr(open + 1, 64));
}

/**
 * @param version 설치된 opennav_docking 판. 모르면 비어 있음
 * @returns 도킹 서버에 버그가 있어 플러그인이 메워야 하면 true. 판을 모르면 앞으로 나올 판(고쳐짐)으로 본다
 */
inline bool needsBackwardFix(const std::optional<PackageVersion> & version)
{
  return version.has_value() && *version < kBackwardFixedVersion;
}

}  // namespace tetra_docking
