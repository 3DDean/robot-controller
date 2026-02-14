#pragma once
#include <mutex>

template <typename T>
struct concurrent_variable
{
	concurrent_variable(T obj)
		: obj(obj)
	{
	}

	concurrent_variable &operator=(const T newValue)
	{
		std::unique_lock lock(accessMutex);

		obj = newValue;
		return *this;
	}

	auto lock()
	{
		return std::move(std::unique_lock(accessMutex));
	}

	operator T() const
	{
		std::unique_lock lock(accessMutex);
		return obj;
	}

	mutable std::mutex accessMutex;
	T obj;
};