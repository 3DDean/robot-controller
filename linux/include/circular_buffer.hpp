#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

template <typename T>
struct circular_buffer
{
	circular_buffer() = default;

	circular_buffer(uint8_t bits)
		: size(1 << bits),
		  head(0),
		  tail(0),
		  mask(size - 1)
	{
		storage.resize(size);
	}

	void push(T element)
	{
		storage[head & mask] = element;
		++head;
	}

	bool pop(T &element)
	{
		if (head == tail)
			return false;
		storage[head & mask] = element;
		++tail;
		return true;
	}

  private:
	uint8_t size;
	uint8_t mask;

	uint8_t head;
	uint8_t tail;
	std::vector<T> storage;
};