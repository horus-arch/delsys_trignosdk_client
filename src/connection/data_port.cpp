/**
 * @file data_port.cpp
 * @brief From the bytes of a data port to the numbers of each radio frame.
 */

#include "connection/data_port.hpp"

#include <cstring>

namespace delsys_trignosdk_client
{
namespace
{

constexpr std::size_t kNumberSize = 4; /**< bytes of one number */
static_assert(sizeof(float) == kNumberSize, "the base sends IEEE floats of 4 bytes");

/**
 * @brief Reads one number, its lowest byte first: this is what `ENDIAN LITTLE` means.
 * @param bytes Its first byte.
 * @return The number.
 */
float numberAt(const std::uint8_t * bytes)
{
  std::uint32_t bits = 0;
  for (std::size_t i = 0; i < kNumberSize; ++i) {
    bits |= static_cast<std::uint32_t>(bytes[i]) << (8 * i);
  }
  float number = 0.0F;
  std::memcpy(&number, &bits, sizeof(number));
  return number;
}

}  // namespace

DataPort::DataPort(Network & network, std::size_t columns) : port_(network)
{
  frame_.columns = columns;
}

void DataPort::begin(std::size_t rows)
{
  frame_.rows = rows;
  frame_.counter = 0;
  frame_.numbers.assign(rows * frame_.columns, 0.0F);
  bytes_.clear();
  position_ = 0;
}

std::optional<Table> DataPort::next()
{
  const Bytes arrived = port_.take();
  const std::size_t size = frame_.numbers.size() * kNumberSize;
  if (size == 0) {
    return std::nullopt;
  }
  bytes_.insert(bytes_.end(), arrived.begin(), arrived.end());
  if (bytes_.size() - position_ < size) {
    bytes_.erase(bytes_.begin(), bytes_.begin() + static_cast<std::ptrdiff_t>(position_));
    position_ = 0;
    return std::nullopt;
  }
  for (std::size_t i = 0; i < frame_.numbers.size(); ++i) {
    frame_.numbers[i] = numberAt(bytes_.data() + position_ + i * kNumberSize);
  }
  position_ += size;
  Table table = frame_;
  table.arrival = port_.arrival();
  ++frame_.counter;
  return table;
}

}  // namespace delsys_trignosdk_client
