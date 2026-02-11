#pragma once
#include <array>
#include <cstddef>

// This class contains utilities for working with packed data

#pragma pack(1)

/**
 * @brief A tuple with no member padding
 *
 */
template <typename T, typename... Ts>
struct packed_tuple
{
	constexpr packed_tuple(const T &t, const Ts &...ts)
		: value(t), rest(ts...)
	{
	}

	constexpr int size() const { return 1 + rest.size(); }

	T value;
	packed_tuple<Ts...> rest;
};

template <typename T>
struct packed_tuple<T>
{
	constexpr packed_tuple(const T &t)
		: value(t)
	{
	}

	constexpr int size() const { return 1; }

	T value;
};

/**
 * @brief Get the total size of parameters
 *
 * @tparam ArgsT
 * @return size_t
 */
template <typename... ArgsT>
static constexpr size_t get_packed_size()
{
	std::array<size_t, sizeof...(ArgsT)> sizeList = {sizeof(ArgsT)...};

	size_t current = 0;
	for (auto size : sizeList)
		current += size;

	return current;
}

#pragma pack()

template <std::size_t i, typename HeadItem, typename... TailItems>
auto &get(const packed_tuple<HeadItem, TailItems...> &tuple)
{
	 if constexpr (i != 0)
	{
		return get<i - 1>(tuple.rest);
	}
	else
	{
		return tuple.value;
	}
}
