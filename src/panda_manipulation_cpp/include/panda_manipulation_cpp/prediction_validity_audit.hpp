#pragma once

#include <cstdint>
#include <exception>
#include <string>
#include <utility>

namespace panda_manipulation_cpp
{
struct PredictionValidityAudit
{
  std::uint32_t validity_checks{0}, bound_rejections{0}, collision_rejections{0};
  bool contact_details_attempted{false};
  std::string first_body_a, first_body_b, details_error;

  template<class Bounds, class Collides, class Contacts>
  bool check(Bounds bounds, Collides collides, Contacts contacts)
  {
    ++validity_checks;
    if (!bounds()) {++bound_rejections; return false;}
    if (!collides()) {return true;}
    ++collision_rejections;
    if (!contact_details_attempted) {
      contact_details_attempted = true;
      try {
        const auto pair = contacts();
        first_body_a = pair.first;
        first_body_b = pair.second;
        if (first_body_a.empty() || first_body_b.empty()) {details_error = "collision result has no contact pair";}
      } catch (const std::exception & error) {
        details_error = "contact detail exception: " + std::string(error.what()).substr(0, 232);
      } catch (...) {
        details_error = "unknown contact detail exception";
      }
    }
    return false;
  }
};
}  // namespace panda_manipulation_cpp
