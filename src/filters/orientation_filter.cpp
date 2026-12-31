/**
 * @file orientation_filter.cpp
 * @brief The choice of the filter.
 */

#include "filters/orientation_filter.hpp"

#include "filters/complementary_filter.hpp"
#include "filters/vqf_filter.hpp"

namespace delsys_trignosdk_client
{

std::unique_ptr<OrientationFilter> makeOrientationFilter(
  Filter filter, bool magnetic_heading, double rate)
{
  switch (filter) {
    case Filter::VQF:
      return std::make_unique<VqfFilter>(magnetic_heading, rate);
    case Filter::COMPLEMENTARY:
      return std::make_unique<ComplementaryFilter>(rate);
    case Filter::DEVICE:
    case Filter::NONE:
      break;
  }
  return nullptr;
}

}  // namespace delsys_trignosdk_client
