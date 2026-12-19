// Copyright 2026
//
// Counts heap allocations on the calling thread while alloc_counter::counting is set.
// Replaces malloc and friends for the whole test binary, so include it in one file only.

#ifndef ALLOC_COUNTER_HPP_
#define ALLOC_COUNTER_HPP_

#include <cstddef>

namespace alloc_counter
{
inline thread_local bool counting = false;
inline thread_local long count = 0;
} // namespace alloc_counter

// The sanitizer runtimes own malloc, there the counts stay zero
#if !defined( __SANITIZE_ADDRESS__ ) && !defined( __SANITIZE_THREAD__ )
extern "C" {
void *__libc_malloc( std::size_t size );
void *__libc_calloc( std::size_t n, std::size_t size );
void *__libc_realloc( void *ptr, std::size_t size );
void *__libc_memalign( std::size_t alignment, std::size_t size );

inline void noteAllocation()
{
  if ( alloc_counter::counting ) {
    ++alloc_counter::count;
  }
}

void *malloc( std::size_t size )
{
  noteAllocation();
  return __libc_malloc( size );
}
void *calloc( std::size_t n, std::size_t size )
{
  noteAllocation();
  return __libc_calloc( n, size );
}
void *realloc( void *ptr, std::size_t size )
{
  noteAllocation();
  return __libc_realloc( ptr, size );
}
void *memalign( std::size_t alignment, std::size_t size )
{
  noteAllocation();
  return __libc_memalign( alignment, size );
}
void *aligned_alloc( std::size_t alignment, std::size_t size )
{
  noteAllocation();
  return __libc_memalign( alignment, size );
}
int posix_memalign( void **ptr, std::size_t alignment, std::size_t size )
{
  noteAllocation();
  *ptr = __libc_memalign( alignment, size );
  return *ptr ? 0 : 12; // ENOMEM
}
}
#endif

#endif // ALLOC_COUNTER_HPP_
