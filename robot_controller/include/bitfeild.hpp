#pragma once
#include <cstddef>
#include <cstdint>
#include <tuple>
#include <vector>

struct bitfeild
{
	bitfeild(uint32_t size)
	{
		auto [bitOffset, byteOffset] = get_offsets(size);
		storage.resize(byteOffset + (bitOffset) ? 1 : 0);
		this->count = size;
	}

	bool operator==(const bitfeild other) const
	{
		if (count != other.count)
			throw std::exception();

		for (int i = 0; i < storage.size(); i++)
		{
			if (storage[i] != other.storage[i])
				return false;
		}
		return true;
	}

	void clear()
	{
		for (auto &&value : storage)
		{
			value = 0;
		}
	}

	void set_bit(const uint32_t index)
	{
		auto [bitOffset, byteOffset] = get_offsets(index);
		if (byteOffset > storage.size())
		{
			// out of bounds
		}
		storage[byteOffset] |= 1 << bitOffset;
	}

	void clear_bit(const uint32_t index)
	{
		auto [bitOffset, byteOffset] = get_offsets(index);
		if (byteOffset > storage.size())
		{
			// out of bounds
		}
		storage[byteOffset] &= ~(1 << bitOffset);
	}

	bool get_bit(const uint32_t index) const
	{
		auto [bitOffset, byteOffset] = get_offsets(index);

		return (storage[byteOffset] & (1 << bitOffset)) ? 1 : 0;
	}

	uint32_t *data()
	{
		return storage.data();
	}

	size_t size() const
	{
		return count;
	}

  private:
	std::pair<uint8_t, uint32_t> get_offsets(uint32_t index) const
	{
		uint8_t bitOffset = index & (31);
		uint32_t byteOffset = index / 32;
		return std::make_pair(bitOffset, byteOffset);
	}

	uint32_t count;
	std::vector<uint32_t> storage;
};