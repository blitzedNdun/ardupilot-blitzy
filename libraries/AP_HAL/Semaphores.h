/**
 * @file Semaphores.h
 * @brief ArduPilot Hardware Abstraction Layer (HAL) semaphore interfaces
 * 
 * This file defines the abstract interfaces for counting semaphores and binary semaphores
 * used throughout the ArduPilot system for thread synchronization and resource protection.
 * The HAL provides platform-independent synchronization primitives with implementations
 * available for ChibiOS, Linux, and other supported platforms.
 * 
 * The semaphore system supports both counting semaphores (Semaphore class) for resource
 * counting and binary semaphores (BinarySemaphore class) for signaling between threads.
 * A RAII wrapper (WithSemaphore) provides automatic semaphore release to prevent deadlocks.
 */

#pragma once

#include "AP_HAL_Namespace.h"

#include <AP_Common/AP_Common.h>

/**
 * @brief Timeout value for blocking semaphore operations that wait indefinitely
 * 
 * This constant is used with take() operations to indicate that the calling thread
 * should block forever until the semaphore becomes available. Use with caution to
 * avoid deadlocks.
 */
#define HAL_SEMAPHORE_BLOCK_FOREVER 0

/**
 * @brief Abstract base class for counting semaphores
 * 
 * The Semaphore class provides a platform-independent interface for counting semaphores,
 * which can be used to control access to a resource pool or implement thread synchronization.
 * Counting semaphores maintain an internal counter that is decremented by take() operations
 * and incremented by give() operations.
 * 
 * @note All semaphores in ArduPilot are recursive, meaning a thread that already holds
 *       the semaphore can take it again. The semaphore must be released (give()) the same
 *       number of times it was acquired (take()) before other threads can acquire it.
 * 
 * @note This class cannot be copied or assigned to prevent resource management issues.
 * 
 * @warning Improper use of semaphores can lead to deadlocks. Always ensure that every
 *          successful take() is matched with a corresponding give(), preferably using
 *          the WITH_SEMAPHORE() macro for automatic cleanup.
 * 
 * @warning Do not call semaphore operations from interrupt service routines (ISRs)
 *          unless specifically documented as ISR-safe. Use BinarySemaphore for ISR
 *          communication patterns.
 */
class AP_HAL::Semaphore {
public:

    /**
     * @brief Default constructor for semaphore
     * 
     * Creates a new semaphore object. The initial state and behavior depend on the
     * concrete implementation provided by the HAL backend.
     */
    Semaphore() {}

    // do not allow copying
    CLASS_NO_COPY(Semaphore);

    /**
     * @brief Attempt to acquire the semaphore with timeout
     * 
     * This method attempts to acquire the semaphore, blocking the calling thread
     * for up to the specified timeout period if the semaphore is not immediately
     * available. The operation decrements the semaphore's internal counter.
     * 
     * @param[in] timeout_ms Maximum time to wait in milliseconds. Use 
     *                       HAL_SEMAPHORE_BLOCK_FOREVER to wait indefinitely.
     * 
     * @return true if the semaphore was successfully acquired within the timeout
     * @return false if the timeout expired before the semaphore could be acquired
     * 
     * @note For recursive semaphores, if the calling thread already holds the
     *       semaphore, this call will succeed immediately and increment the
     *       internal recursion counter.
     * 
     * @warning When using HAL_SEMAPHORE_BLOCK_FOREVER, ensure the semaphore will
     *          eventually become available to avoid indefinite blocking.
     * 
     * @warning The return value must be checked to avoid operating on unprotected
     *          resources. Use the WARN_IF_UNUSED attribute to catch unchecked calls.
     */
    virtual bool take(uint32_t timeout_ms) WARN_IF_UNUSED = 0 ;
    
    /**
     * @brief Attempt to acquire the semaphore without blocking
     * 
     * This method attempts to acquire the semaphore immediately without blocking
     * the calling thread. It is equivalent to calling take(0).
     * 
     * @return true if the semaphore was successfully acquired immediately
     * @return false if the semaphore was not available and would require blocking
     * 
     * @note This method is useful for polling-style operations where the thread
     *       cannot afford to block and can perform alternative actions if the
     *       resource is unavailable.
     * 
     * @warning The return value must be checked to avoid operating on unprotected
     *          resources. Use the WARN_IF_UNUSED attribute to catch unchecked calls.
     */
    virtual bool take_nonblocking() WARN_IF_UNUSED = 0;

    /**
     * @brief Acquire the semaphore, blocking indefinitely until available
     * 
     * This method will block the calling thread indefinitely until the semaphore
     * becomes available. It is equivalent to calling take(HAL_SEMAPHORE_BLOCK_FOREVER)
     * but does not return a value since it will always eventually succeed.
     * 
     * @note This method should only be used when you are certain that the semaphore
     *       will eventually become available and when indefinite blocking is acceptable.
     * 
     * @warning This method can cause indefinite blocking if the semaphore is never
     *          released by other threads. Use with extreme caution in real-time systems.
     * 
     * @warning Prefer using the WITH_SEMAPHORE() macro instead of this method to
     *          ensure automatic cleanup and prevent resource leaks.
     */
    // a variant that blocks forever
    #pragma GCC diagnostic push
    #pragma GCC diagnostic ignored "-Wunused-result"
    virtual void take_blocking() { take(HAL_SEMAPHORE_BLOCK_FOREVER); };
    #pragma GCC diagnostic pop
    
    /**
     * @brief Release the semaphore
     * 
     * This method releases the semaphore, incrementing the internal counter and
     * potentially allowing other waiting threads to acquire it. For recursive
     * semaphores, this decrements the recursion counter.
     * 
     * @return true if the semaphore was successfully released
     * @return false if an error occurred during release (implementation-dependent)
     * 
     * @note For recursive semaphores, the semaphore is only truly released when
     *       give() has been called the same number of times as successful take()
     *       operations by the current thread.
     * 
     * @warning Only the thread that successfully acquired the semaphore should
     *          call give(). Calling give() without owning the semaphore may
     *          result in undefined behavior.
     * 
     * @warning Always ensure that give() is called for every successful take()
     *          to prevent resource leaks and potential deadlocks.
     */
    virtual bool give() = 0;
    
    /**
     * @brief Virtual destructor for proper cleanup
     * 
     * Ensures proper cleanup of semaphore resources when derived objects are destroyed.
     * Concrete implementations should handle any platform-specific cleanup in their
     * destructors.
     */
    virtual ~Semaphore(void) {}
};

/**
 * @brief RAII wrapper class for automatic semaphore management
 * 
 * The WithSemaphore class implements the Resource Acquisition Is Initialization (RAII)
 * pattern for semaphores, automatically acquiring the semaphore on construction and
 * releasing it on destruction. This eliminates the risk of forgetting to release
 * semaphores and prevents resource leaks even in the presence of exceptions or
 * early returns.
 * 
 * This class is typically used through the WITH_SEMAPHORE() macro rather than
 * directly instantiated, as the macro handles proper naming and scope management.
 * 
 * @note This class works only with counting semaphores (AP_HAL::Semaphore), not
 *       with binary semaphores (AP_HAL::BinarySemaphore).
 * 
 * @note The semaphore acquisition uses take_blocking(), which will wait indefinitely
 *       for the semaphore to become available. This ensures the constructor always
 *       succeeds but may cause indefinite blocking.
 * 
 * @warning Do not create multiple WithSemaphore objects for the same semaphore
 *          in nested scopes unless the semaphore supports recursive locking.
 * 
 * @warning Be careful when using WithSemaphore in functions that may not return
 *          normally (e.g., those that call panic() or reset the system).
 * 
 * Example usage:
 * @code
 * AP_HAL::Semaphore my_semaphore;
 * 
 * void protected_function() {
 *     WITH_SEMAPHORE(my_semaphore);
 *     // Critical section - semaphore is held
 *     // ... protected operations ...
 *     // Semaphore automatically released when function exits
 * }
 * @endcode
 */
class WithSemaphore {
public:
    /**
     * @brief Construct RAII guard with semaphore pointer
     * 
     * Constructs a WithSemaphore object that will manage the lifetime of the
     * specified semaphore. The semaphore is acquired during construction using
     * take_blocking().
     * 
     * @param[in] mtx Pointer to the semaphore to manage. Must not be nullptr.
     * @param[in] line Source line number for debugging purposes (typically __LINE__)
     * 
     * @note This constructor will block indefinitely until the semaphore is acquired.
     * 
     * @warning The semaphore pointer must remain valid for the lifetime of this object.
     */
    WithSemaphore(AP_HAL::Semaphore *mtx, uint32_t line);
    
    /**
     * @brief Construct RAII guard with semaphore reference
     * 
     * Constructs a WithSemaphore object that will manage the lifetime of the
     * specified semaphore. The semaphore is acquired during construction using
     * take_blocking().
     * 
     * @param[in] mtx Reference to the semaphore to manage
     * @param[in] line Source line number for debugging purposes (typically __LINE__)
     * 
     * @note This constructor will block indefinitely until the semaphore is acquired.
     */
    WithSemaphore(AP_HAL::Semaphore &mtx, uint32_t line);

    /**
     * @brief Destructor that automatically releases the semaphore
     * 
     * The destructor automatically calls give() on the managed semaphore,
     * ensuring that the semaphore is properly released when the WithSemaphore
     * object goes out of scope.
     * 
     * @note This destructor is called automatically when the object goes out
     *       of scope, making semaphore management exception-safe and preventing
     *       resource leaks.
     */
    ~WithSemaphore();
private:
    /**
     * @brief Reference to the managed semaphore
     * 
     * Internal reference to the semaphore being managed by this RAII wrapper.
     * The semaphore is acquired in the constructor and released in the destructor.
     */
    AP_HAL::Semaphore &_mtx;
};

/**
 * @brief Macro for creating RAII semaphore guards with automatic cleanup
 * 
 * The WITH_SEMAPHORE macro creates a WithSemaphore RAII guard object that
 * automatically acquires the specified semaphore and releases it when the
 * current scope exits. This is the recommended way to use semaphores in
 * ArduPilot to prevent resource leaks and deadlocks.
 * 
 * The macro uses the GCC __COUNTER__ builtin to generate unique variable names,
 * allowing multiple WITH_SEMAPHORE calls in the same scope without naming conflicts.
 * 
 * @param[in] sem The semaphore to acquire (either pointer or reference)
 * 
 * @note The semaphore will be acquired using take_blocking(), which waits
 *       indefinitely for the semaphore to become available.
 * 
 * @note Only works with counting semaphores (AP_HAL::Semaphore), not with
 *       binary semaphores (AP_HAL::BinarySemaphore).
 * 
 * @warning Use WITH_SEMAPHORE at the beginning of the scope that needs protection.
 *          The semaphore is held until the end of the current scope (until the
 *          closing brace '}').
 * 
 * @warning Do not use WITH_SEMAPHORE in loops or frequently called code paths
 *          without considering the performance implications of semaphore acquisition.
 * 
 * Example usage:
 * @code
 * AP_HAL::Semaphore data_lock;
 * int shared_data = 0;
 * 
 * void update_data(int new_value) {
 *     WITH_SEMAPHORE(data_lock);  // Acquire lock for this scope
 *     shared_data = new_value;    // Protected operation
 *     // Lock automatically released at end of scope
 * }
 * 
 * void multiple_operations() {
 *     {
 *         WITH_SEMAPHORE(data_lock);  // First critical section
 *         shared_data += 10;
 *     }  // Lock released here
 *     
 *     // Unprotected operations can happen here
 *     
 *     {
 *         WITH_SEMAPHORE(data_lock);  // Second critical section
 *         shared_data *= 2;
 *     }  // Lock released here
 * }
 * @endcode
 */
// From: https://stackoverflow.com/questions/19666142/why-is-a-level-of-indirection-needed-for-this-concatenation-macro
#define WITH_SEMAPHORE( sem ) JOIN( sem, __AP_LINE__, __COUNTER__ )

/**
 * @brief Helper macro for WITH_SEMAPHORE variable name generation
 * 
 * This macro provides a level of indirection needed for proper macro expansion
 * when concatenating the semaphore variable name with line numbers and counters.
 * 
 * @param[in] sem The semaphore object
 * @param[in] line Line number (typically __AP_LINE__)
 * @param[in] counter Unique counter (typically __COUNTER__)
 */
#define JOIN( sem, line, counter ) _DO_JOIN( sem, line, counter )

/**
 * @brief Final macro expansion for WITH_SEMAPHORE variable generation
 * 
 * This macro performs the actual token concatenation to create a unique
 * WithSemaphore variable name for each WITH_SEMAPHORE usage.
 * 
 * @param[in] sem The semaphore object
 * @param[in] line Line number for debugging
 * @param[in] counter Unique counter for name generation
 */
#define _DO_JOIN( sem, line, counter ) WithSemaphore _getsem ## counter(sem, line)

/**
 * @brief Abstract base class for binary semaphores
 * 
 * The BinarySemaphore class provides a platform-independent interface for binary
 * semaphores, which are synchronization primitives that can be in one of two states:
 * signaled (available) or non-signaled (unavailable). Binary semaphores are typically
 * used for signaling between threads, especially in producer-consumer scenarios
 * and interrupt-to-thread communication.
 * 
 * Unlike counting semaphores, binary semaphores do not maintain a count and cannot
 * be acquired multiple times by the same thread. They are ideal for event notification
 * and simple mutual exclusion where only two states (locked/unlocked) are needed.
 * 
 * @note Binary semaphores are not recursive. Once acquired, they must be released
 *       before they can be acquired again, even by the same thread.
 * 
 * @note Binary semaphores support ISR-safe operations through signal_ISR(), making
 *       them suitable for interrupt-to-thread communication patterns.
 * 
 * @note This class cannot be copied or assigned to prevent resource management issues.
 * 
 * @warning Binary semaphores cannot be used with the WITH_SEMAPHORE() macro. Use
 *          manual wait/signal pairs with proper error handling.
 * 
 * @warning When using binary semaphores for mutual exclusion, ensure that the thread
 *          that calls wait() is the same thread that calls signal() to avoid
 *          priority inversion and other synchronization issues.
 */
class AP_HAL::BinarySemaphore {
public:
    /**
     * @brief Construct a binary semaphore with specified initial state
     * 
     * Creates a binary semaphore that can be in either signaled or non-signaled state.
     * The initial state determines whether a wait() call immediately after construction
     * would block or succeed immediately.
     * 
     * @param[in] initial_state Initial state of the semaphore:
     *                         - true: semaphore starts in signaled state (wait() won't block)
     *                         - false: semaphore starts in non-signaled state (wait() will block)
     * 
     * @note The default initial state is false (non-signaled), which is appropriate
     *       for most synchronization scenarios where you want to wait for an event
     *       to occur.
     * 
     * @note For event notification patterns, typically start with false and have
     *       the producer call signal() to notify waiting consumers.
     */
    BinarySemaphore(bool initial_state=false) {}

    // do not allow copying
    CLASS_NO_COPY(BinarySemaphore);

    /**
     * @brief Wait for the semaphore to be signaled with timeout
     * 
     * This method waits for the binary semaphore to be in the signaled state.
     * If the semaphore is already signaled, the method returns immediately and
     * transitions the semaphore to the non-signaled state. If the semaphore is
     * not signaled, the calling thread blocks for up to the specified timeout.
     * 
     * @param[in] timeout_us Maximum time to wait in microseconds. Use 0 for
     *                      non-blocking operation.
     * 
     * @return true if the semaphore was successfully acquired (became signaled)
     *              within the timeout period
     * @return false if the timeout expired before the semaphore became signaled
     * 
     * @note Unlike counting semaphores, the timeout is specified in microseconds
     *       to provide finer granularity for time-critical operations.
     * 
     * @note This operation is atomic - if it succeeds, the semaphore transitions
     *       from signaled to non-signaled state in a single operation.
     * 
     * @warning The return value must be checked to determine if the semaphore
     *          was actually acquired. Operating without checking the return value
     *          may lead to race conditions.
     * 
     * @warning Do not call this method from interrupt service routines (ISRs).
     *          ISRs should only call signal_ISR().
     */
    virtual bool wait(uint32_t timeout_us) WARN_IF_UNUSED = 0 ;
    
    /**
     * @brief Wait for the semaphore to be signaled, blocking indefinitely
     * 
     * This method waits indefinitely for the binary semaphore to be signaled.
     * It will block the calling thread until another thread calls signal() or
     * signal_ISR() on this semaphore.
     * 
     * @return true when the semaphore becomes signaled (this method always succeeds)
     * @return false only in error conditions (implementation-dependent)
     * 
     * @note This method should only be used when you are certain that another
     *       thread will eventually signal the semaphore.
     * 
     * @warning This method can cause indefinite blocking if no other thread
     *          signals the semaphore. Use with caution in real-time systems.
     * 
     * @warning Do not call this method from interrupt service routines (ISRs).
     *          ISRs should only call signal_ISR().
     * 
     * @warning Prefer using wait() with a reasonable timeout instead of this
     *          method to maintain system responsiveness.
     */
    virtual bool wait_blocking() = 0;
    
    /**
     * @brief Attempt to wait for the semaphore without blocking
     * 
     * This method checks if the binary semaphore is currently signaled and acquires
     * it immediately if available. If the semaphore is not signaled, the method
     * returns immediately without blocking the calling thread.
     * 
     * @return true if the semaphore was signaled and successfully acquired
     * @return false if the semaphore was not signaled (would require blocking)
     * 
     * @note This method is equivalent to calling wait(0) and is provided for
     *       convenience and code clarity.
     * 
     * @note This method is useful in polling scenarios where the thread cannot
     *       afford to block and can perform alternative actions if the semaphore
     *       is not available.
     * 
     * @warning The return value must be checked to determine if the semaphore
     *          was actually acquired before proceeding with protected operations.
     */
    virtual bool wait_nonblocking() { return wait(0); }

    /**
     * @brief Signal the semaphore (set to signaled state)
     * 
     * This method signals the binary semaphore, transitioning it from non-signaled
     * to signaled state. If any threads are waiting on this semaphore, one of them
     * will be awakened. If no threads are waiting, the semaphore remains in the
     * signaled state until a thread calls wait().
     * 
     * @note Multiple calls to signal() without intervening wait() calls have the
     *       same effect as a single call - the semaphore remains signaled.
     * 
     * @note This method is typically called by producer threads to notify consumer
     *       threads that an event has occurred or data is available.
     * 
     * @note This method may or may not be safe to call from interrupt service
     *       routines, depending on the HAL implementation. Use signal_ISR() for
     *       guaranteed ISR safety.
     * 
     * @warning Excessive calls to signal() without corresponding wait() calls
     *          do not queue up - the semaphore remains signaled with only one
     *          "signal" available.
     */
    virtual void signal() = 0;
    
    /**
     * @brief Signal the semaphore from interrupt service routine context
     * 
     * This method provides an ISR-safe way to signal the binary semaphore from
     * interrupt service routines. It performs the same logical operation as signal()
     * but is guaranteed to be safe for use in interrupt contexts.
     * 
     * @note This method is essential for interrupt-to-thread communication patterns
     *       where hardware interrupts need to wake up waiting threads.
     * 
     * @note The default implementation simply calls signal(), but platform-specific
     *       implementations may provide optimized ISR-safe versions.
     * 
     * @note ISR-safe operations typically avoid blocking, memory allocation, and
     *       other operations that are unsafe in interrupt context.
     * 
     * @warning Only call this method from actual interrupt service routines or
     *          other contexts where ISR safety is required.
     * 
     * @warning Keep ISR execution time minimal. This method should complete quickly
     *          to avoid affecting system interrupt latency.
     * 
     * @warning Some platform implementations may have restrictions on which
     *          interrupts can safely call this method (e.g., only certain priority
     *          levels may be supported).
     */
    virtual void signal_ISR() { signal(); }
    
    /**
     * @brief Virtual destructor for proper cleanup
     * 
     * Ensures proper cleanup of binary semaphore resources when derived objects
     * are destroyed. Concrete implementations should handle any platform-specific
     * cleanup in their destructors.
     * 
     * @note Any threads waiting on this semaphore when it is destroyed may
     *       experience undefined behavior. Ensure all threads have stopped
     *       using the semaphore before destruction.
     */
    virtual ~BinarySemaphore(void) {}
};
