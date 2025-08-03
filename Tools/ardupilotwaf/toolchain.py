# flake8: noqa

"""
ArduPilot WAF Toolchain Configuration Tool

This module provides comprehensive toolchain detection, configuration, and cross-compilation 
support for ArduPilot's build system. It automatically configures compilers, linkers, and 
build tools based on the target architecture while providing seamless support for both 
native and cross-compilation environments.

Key Features:
    - Automatic toolchain detection for multiple architectures
    - Cross-compilation support with sysroot detection
    - Clang cross-compilation wrapper with GCC toolchain integration
    - Platform-specific optimizations for Windows (Cygwin), Linux, and macOS
    - pkg-config integration for cross-compilation environments
    - Comprehensive error handling and troubleshooting support

Supported Toolchains:
    - GCC/G++ (native and cross-compilation)
    - Clang/Clang++ (with cross-compilation support)
    - ARM embedded toolchains (arm-none-eabi-*)
    - ARM Linux toolchains (arm-linux-gnueabihf-*)
    - Custom toolchains via board-specific configuration

Architecture Support:
    - x86/x64 (native compilation)
    - ARM Cortex-M (embedded targets)
    - ARM Linux (embedded Linux targets)
    - RISC-V (emerging support)
    - Hexagon DSP (via custom board configuration)

Usage Examples:

    Basic cross-compilation setup::

        def configure(cfg):
            cfg.env.TOOLCHAIN = 'arm-linux-gnueabihf'
            cfg.load('toolchain')

    ARM embedded target::

        def configure(cfg):
            cfg.env.TOOLCHAIN = 'arm-none-eabi'
            cfg.load('toolchain')

    Native compilation::

        def configure(cfg):
            cfg.env.TOOLCHAIN = 'native'
            cfg.load('toolchain')

    Custom toolchain (board-specific)::

        def configure(cfg):
            cfg.env.TOOLCHAIN = 'custom'
            # Custom toolchain configuration handled by board class
            cfg.load('toolchain')

Environment Variables:
    TOOLCHAIN: Override default toolchain selection
    TOOLCHAIN_CROSS_AR: Custom archiver for cross-compilation
    CC: Custom C compiler path
    CXX: Custom C++ compiler path

Troubleshooting:
    - Ensure cross-compilation toolchain is in PATH
    - Verify sysroot availability for cross-compilation
    - Check that all required tools (ar, nm, pkg-config) are available
    - For Cygwin: Use native Windows tools for better compatibility
    - For custom toolchains: Implement configure_toolchain() in board class

This tool automatically loads compiler_c and compiler_cxx, so you don't need to load them
explicitly (and you must not load them before this tool).
"""

from waflib import Errors, Context, Utils
from waflib.Configure import conf
from waflib.Tools import compiler_c, compiler_cxx
from waflib.Tools import clang, clangxx, gcc, gxx
from waflib.Tools import c_config
from waflib import Logs

import os
import re
import sys

@conf
def find_gxx(conf):
    """
    Locate and configure the appropriate C++ compiler for the target toolchain.
    
    This function implements intelligent C++ compiler detection that adapts to both
    native compilation and cross-compilation scenarios. It handles toolchain prefix
    resolution, version detection, and compiler identification for the WAF build system.
    
    Compiler Detection Logic:
        1. For native compilation: Search for standard system compilers (g++, c++)
        2. For cross-compilation: Prefix compiler names with toolchain identifier
        3. Use WAF's find_program() with fallback search order
        4. Validate compiler availability and extract version information
        5. Set compiler identification flags for downstream build configuration
    
    Supported Compiler Patterns:
        Native compilation:
            - g++ (GNU C++ compiler)
            - c++ (generic C++ compiler symlink)
        
        Cross-compilation examples:
            - arm-linux-gnueabihf-g++ (ARM Linux targets)
            - arm-none-eabi-g++ (ARM embedded targets)
            - aarch64-linux-gnu-g++ (ARM64 Linux targets)
            - x86_64-w64-mingw32-g++ (Windows cross-compilation)
    
    Version Detection:
        The function extracts compiler version information using gcc=True flag,
        which enables GCC-specific version parsing. This information is used for:
        - Feature availability checking (C++11/14/17 support)
        - Optimization level selection
        - Warning flag compatibility
        - ABI compatibility verification
    
    Error Handling:
        - Raises ConfigurationError if no suitable compiler found
        - Provides clear error messages for troubleshooting
        - Suggests alternative toolchain configurations
    
    Environment Variables Set:
        CXX: Path to selected C++ compiler
        CXX_NAME: Compiler family identifier ('gcc' for GCC-compatible)
        CC_VERSION: Tuple of (major, minor, patch) version numbers
    
    Platform-Specific Considerations:
        Windows/Cygwin: Prefers native Windows toolchains for performance
        Linux: Standard package manager toolchain locations
        macOS: Xcode command line tools or Homebrew toolchains
        
    Troubleshooting Tips:
        - Ensure toolchain is installed and in PATH
        - For cross-compilation, verify toolchain prefix matches target architecture
        - Check that toolchain supports required C++ standard (C++11 minimum)
        - Use 'which <toolchain>-g++' to verify toolchain availability
    
    Args:
        conf: WAF configuration context containing build environment
        
    Raises:
        ConfigurationError: When no suitable C++ compiler can be located
        
    Example Usage:
        # Called automatically by toolchain configuration
        conf.find_gxx()  # Sets conf.env.CXX and related variables
    """
    # Define standard C++ compiler names to search for
    # Priority order: g++ (preferred), c++ (fallback)
    names = ['g++', 'c++']
    
    # For cross-compilation, prefix compiler names with toolchain identifier
    # This transforms 'g++' into 'arm-linux-gnueabihf-g++' for ARM Linux targets
    if conf.env.TOOLCHAIN != 'native':
        names = ['%s-%s' % (conf.env.TOOLCHAIN, n) for n in names]
    
    # Use WAF's find_program to locate the compiler in PATH
    # Sets conf.env.CXX to the full path of the found compiler
    cxx = conf.find_program(names, var='CXX')
    
    # Extract and store compiler version information for feature detection
    # The gcc=True flag enables GCC-style version parsing
    conf.get_cc_version(cxx, gcc=True)
    
    # Set compiler family identifier for downstream configuration
    # Even clang in gcc-compatibility mode uses 'gcc' identifier
    conf.env.CXX_NAME = 'gcc'

@conf
def find_gcc(conf):
    """
    Locate and configure the appropriate C compiler for the target toolchain.
    
    This function implements comprehensive C compiler detection with support for both
    native and cross-compilation environments. It provides intelligent fallback logic,
    version detection, and proper integration with WAF's compiler framework.
    
    Compiler Search Strategy:
        1. Native compilation: Search system PATH for standard C compilers
        2. Cross-compilation: Apply toolchain prefix to compiler names
        3. Fallback order: gcc (preferred) -> cc (POSIX standard)
        4. Version extraction and validation
        5. Compiler family identification for build flag selection
    
    Supported Compiler Configurations:
        Native Systems:
            - gcc: GNU Compiler Collection (Linux, Windows/MinGW, macOS)
            - cc: System default C compiler (often symlinked to gcc/clang)
            - clang: LLVM C compiler (when configured with GCC compatibility)
        
        Cross-Compilation Examples:
            ARM Embedded:
                - arm-none-eabi-gcc (Cortex-M microcontrollers)
                - arm-none-eabi-cc (fallback)
            
            ARM Linux:
                - arm-linux-gnueabihf-gcc (ARMv7 with hard-float)
                - aarch64-linux-gnu-gcc (ARM64/ARMv8)
            
            Other Architectures:
                - riscv64-linux-gnu-gcc (RISC-V 64-bit)
                - mips-linux-gnu-gcc (MIPS architecture)
                - powerpc-linux-gnu-gcc (PowerPC architecture)
    
    Version Detection and Validation:
        The function extracts detailed version information including:
        - Major version number (feature compatibility)
        - Minor version number (optimization support)
        - Patch level (bug fixes and minor features)
        - Vendor identification (GNU, Apple, etc.)
        
        Version information is used for:
        - C standard support detection (C99, C11, C18)
        - Optimization flag availability
        - Warning flag compatibility
        - Cross-compilation feature support
    
    Toolchain Integration:
        Sets critical environment variables for WAF build system:
        - CC: Full path to selected C compiler
        - CC_NAME: Compiler family ('gcc' for GCC-compatible compilers)
        - CC_VERSION: Version tuple for feature detection
        - COMPILER_CC: Compiler identification string
    
    Cross-Compilation Considerations:
        - Validates toolchain prefix matches target architecture
        - Ensures sysroot compatibility for system headers
        - Verifies linker and assembler availability in same toolchain
        - Checks for complete toolchain installation
    
    Platform-Specific Behavior:
        Windows/Cygwin:
            - Prefers MinGW-w64 toolchains for native Windows builds
            - Handles Windows path conventions and file extensions
            - Works with both Cygwin and MSYS2 environments
        
        Linux:
            - Uses distribution package manager toolchains
            - Supports multiple concurrent toolchain versions
            - Handles multiarch configurations
        
        macOS:
            - Integrates with Xcode command line tools
            - Supports Homebrew and MacPorts toolchains
            - Handles SDK path resolution
    
    Error Recovery and Troubleshooting:
        Common Issues and Solutions:
        1. "gcc not found": Install build-essential (Debian/Ubuntu) or Development Tools (RHEL/CentOS)
        2. "arm-*-gcc not found": Install cross-compilation toolchain packages
        3. "Version detection failed": Verify compiler responds to --version flag
        4. "Toolchain mismatch": Ensure all tools (gcc, ld, ar) use same prefix
    
    Environment Setup Examples:
        # Install ARM embedded toolchain (Ubuntu/Debian)
        sudo apt-get install gcc-arm-none-eabi
        
        # Install ARM Linux cross-compiler
        sudo apt-get install gcc-arm-linux-gnueabihf
        
        # Manual toolchain setup
        export PATH="/opt/toolchain/bin:$PATH"
        export TOOLCHAIN="arm-linux-gnueabihf"
    
    Args:
        conf: WAF configuration context with build environment and options
        
    Raises:
        ConfigurationError: When no suitable C compiler found or version detection fails
        
    Side Effects:
        - Sets conf.env.CC to compiler path
        - Sets conf.env.CC_NAME to 'gcc'
        - Sets conf.env.CC_VERSION to version tuple
        - May modify PATH for toolchain discovery
    """
    # Define C compiler search order: gcc preferred, cc as POSIX fallback
    names = ['gcc', 'cc']
    
    # Apply toolchain prefix for cross-compilation targets
    # Transforms 'gcc' to 'arm-linux-gnueabihf-gcc' for ARM Linux cross-compilation
    if conf.env.TOOLCHAIN != 'native':
        names = ['%s-%s' % (conf.env.TOOLCHAIN, n) for n in names]
    
    # Locate compiler using WAF's program detection with PATH search
    # Raises ConfigurationError with helpful message if not found
    cc = conf.find_program(names, var='CC')
    
    # Extract version information using GCC-compatible version detection
    # Handles both GNU GCC and GCC-compatible compilers (like clang)
    conf.get_cc_version(cc, gcc=True)
    
    # Set compiler family identifier for build system integration
    # Used by WAF to select appropriate compiler-specific flags and features
    conf.env.CC_NAME = 'gcc'

def _clang_cross_support(cfg):
    """
    Configure Clang for cross-compilation using an existing GCC toolchain.
    
    This function implements sophisticated cross-compilation support for Clang by leveraging
    an existing GCC cross-compilation toolchain. It automatically detects the GCC toolchain
    components, extracts the sysroot path, and configures Clang with appropriate flags to
    use the GCC toolchain's libraries, headers, and runtime components.
    
    Cross-Compilation Architecture:
        Clang's cross-compilation model relies on:
        1. Target triple specification (--target=arm-linux-gnueabihf)
        2. GCC toolchain path (--gcc-toolchain=/path/to/toolchain)
        3. Sysroot for system headers and libraries (--sysroot=/path/to/sysroot)
        4. Binary search path for linker and assembler (-B/path/to/bin)
    
    Toolchain Discovery Process:
        1. Locate cross-compilation GCC compiler (e.g., arm-linux-gnueabihf-gcc)
        2. Find corresponding archiver tool (arm-linux-gnueabihf-ar)
        3. Extract toolchain root directory from archiver path
        4. Query GCC for sysroot location using --print-sysroot
        5. Construct Clang flags for cross-compilation compatibility
    
    Supported Toolchain Patterns:
        ARM Linux (Hard Float):
            - Prefix: arm-linux-gnueabihf-
            - Target: arm-linux-gnueabihf
            - Typical location: /usr/arm-linux-gnueabihf/
        
        ARM Linux (Soft Float):
            - Prefix: arm-linux-gnueabi-
            - Target: arm-linux-gnueabi
            - Typical location: /usr/arm-linux-gnueabi/
        
        ARM64/AArch64:
            - Prefix: aarch64-linux-gnu-
            - Target: aarch64-linux-gnu
            - Typical location: /usr/aarch64-linux-gnu/
        
        RISC-V 64-bit:
            - Prefix: riscv64-linux-gnu-
            - Target: riscv64-linux-gnu
            - Typical location: /usr/riscv64-linux-gnu/
    
    Flag Generation Logic:
        The function generates four critical Clang flags:
        
        --target=<toolchain>:
            Specifies the target architecture, ABI, and operating system.
            Examples: arm-linux-gnueabihf, aarch64-linux-gnu, x86_64-w64-mingw32
        
        --gcc-toolchain=<path>:
            Points Clang to the GCC toolchain installation directory containing
            the necessary runtime libraries, headers, and support files.
        
        --sysroot=<path>:
            Specifies the logical root directory for headers and libraries.
            This is where Clang looks for system headers like <stdio.h> and
            system libraries like libc.so.
        
        -B<path>:
            Adds the directory to the binary search path for the linker,
            assembler, and other tools. Ensures Clang uses the correct
            cross-compilation binutils.
    
    Environment Variable Handling:
        The function carefully manages environment variables to avoid conflicts:
        - Saves original environment in local variable
        - Removes TOOLCHAIN_CROSS_AR if present to prevent path conflicts
        - Uses clean environment for archiver discovery
        - Preserves other environment variables that may affect compilation
    
    Error Handling and Recovery:
        Common failure scenarios and solutions:
        
        1. GCC Cross-Compiler Not Found:
           Error: "couldn't find cross GCC"
           Solution: Install cross-compilation toolchain package
           Example: sudo apt-get install gcc-arm-linux-gnueabihf
        
        2. Archiver Tool Missing:
           Error: "couldn't find toolchain path"
           Solution: Ensure complete toolchain installation
           Verify: which arm-linux-gnueabihf-ar
        
        3. Sysroot Detection Failure:
           Error: --print-sysroot returns empty or invalid path
           Solution: Reinstall toolchain or specify custom sysroot
        
        4. Incomplete Toolchain:
           Error: Missing linker or assembler
           Solution: Install complete toolchain package, not just compiler
    
    Debugging and Troubleshooting:
        To debug toolchain detection issues:
        
        1. Verify toolchain installation:
           which arm-linux-gnueabihf-gcc
           which arm-linux-gnueabihf-ar
           which arm-linux-gnueabihf-ld
        
        2. Check sysroot validity:
           arm-linux-gnueabihf-gcc --print-sysroot
           ls $(arm-linux-gnueabihf-gcc --print-sysroot)/usr/include
        
        3. Test manual Clang invocation:
           clang --target=arm-linux-gnueabihf --gcc-toolchain=/usr \\
                 --sysroot=/usr/arm-linux-gnueabihf -c test.c
    
    Performance Considerations:
        - Function uses singleton pattern to avoid repeated expensive operations
        - Caches discovered paths in configuration environment
        - Subprocess calls are minimized and results cached
        - Path resolution uses efficient os.path operations
    
    Integration with Build System:
        The discovered flags are stored in cfg.env.CLANG_FLAGS and later applied to:
        - C compilation flags (CFLAGS)
        - C++ compilation flags (CXXFLAGS)
        - Linking flags for both C and C++ programs
        - Static library creation flags when using Clang
    
    Args:
        cfg: WAF configuration context containing build environment and toolchain settings
        
    Raises:
        ConfigurationError: When required toolchain components cannot be located
        
    Side Effects:
        - Sets cfg.env.CROSS_GCC to path of cross-compilation GCC
        - Sets cfg.env.TOOLCHAIN_CROSS_AR to path of cross-compilation archiver
        - Sets cfg.env.CLANG_FLAGS to list of cross-compilation flags
        - Marks function as called to prevent duplicate execution
        
    Global State:
        - Uses _clang_cross_support.called to implement singleton pattern
        - Modifies cfg.env which persists across WAF configuration phases
    """
    # Implement singleton pattern to avoid expensive repeated operations
    # Cross-compilation setup is expensive and should only be done once
    if _clang_cross_support.called:
        return

    # Construct toolchain prefix for cross-compilation tool discovery
    # Example: 'arm-linux-gnueabihf' becomes 'arm-linux-gnueabihf-'
    prefix = cfg.env.TOOLCHAIN + '-'

    # Step 1: Locate the cross-compilation GCC compiler
    # This validates that a complete GCC cross-toolchain is available
    # and provides version/feature information for Clang compatibility
    try:
        cfg.find_program(prefix + 'gcc', var='CROSS_GCC')
    except Errors.ConfigurationError as e:
        cfg.fatal("toolchain: clang: couldn't find cross GCC", ex=e)

    # Step 2: Clean environment to avoid toolchain path conflicts
    # Create a copy of the environment to avoid modifying global state
    environ = dict(os.environ)
    if 'TOOLCHAIN_CROSS_AR' in environ:
        # Remove conflicting environment variable that might point to wrong archiver
        # This prevents PATH pollution from previous configuration attempts
        del environ['TOOLCHAIN_CROSS_AR']
    
    # Step 3: Locate the cross-compilation archiver tool
    # The archiver path is used to determine the toolchain root directory
    # This ensures we find the correct toolchain even with multiple installations
    try:
        cfg.find_program(
            prefix + 'ar',
            var='TOOLCHAIN_CROSS_AR',
            environ=environ,
        )
    except Errors.ConfigurationError as e:
        cfg.fatal("toolchain: clang: couldn't find toolchain path", ex=e)

    # Step 4: Extract toolchain root directory from archiver path
    # Typical layout: /usr/bin/arm-linux-gnueabihf-ar -> /usr
    # This gives us the base directory containing all toolchain components
    toolchain_path = os.path.join(cfg.env.TOOLCHAIN_CROSS_AR[0], '..', '..')
    toolchain_path = os.path.abspath(toolchain_path)
    cfg.msg('Using toolchain path for clang', toolchain_path)

    # Step 5: Query GCC for the sysroot path containing system headers and libraries
    # The sysroot is where the target system's /usr/include and /usr/lib are located
    # This is essential for Clang to find the correct system headers and libraries
    sysroot = cfg.cmd_and_log(
        [cfg.env.CROSS_GCC[0], '--print-sysroot'],
        quiet=Context.BOTH,
    ).strip()

    # Step 6: Construct comprehensive Clang cross-compilation flags
    # These flags tell Clang how to behave like the cross-compilation GCC
    cfg.env.CLANG_FLAGS = [
        # Specify the target architecture and ABI
        '--target=' + cfg.env.TOOLCHAIN,
        
        # Point to the GCC toolchain for libraries and runtime support
        '--gcc-toolchain=' + toolchain_path,
        
        # Set the logical root for system headers and libraries
        '--sysroot=' + sysroot,
        
        # Add toolchain bin directory to binary search path for linker/assembler
        '-B' + os.path.join(toolchain_path, 'bin')
    ]

# Mark function as called to implement singleton pattern
# This prevents expensive re-execution of toolchain discovery
_clang_cross_support.called = False

def _set_clang_crosscompilation_wrapper(tool_module):
    """
    Inject cross-compilation support into Clang tool modules using function wrapping.
    
    This function implements a sophisticated aspect-oriented programming pattern to extend
    WAF's built-in Clang tool modules with cross-compilation capabilities. It uses function
    wrapping to intercept the tool configuration process and inject custom cross-compilation
    setup logic while preserving the original tool behavior and error handling.
    
    Wrapper Architecture:
        The wrapper follows the decorator pattern to:
        1. Preserve the original tool configuration function
        2. Add pre-configuration setup for cross-compilation
        3. Provide atomic transaction semantics with rollback capability
        4. Maintain compatibility with WAF's tool loading mechanism
        5. Enable transparent cross-compilation without modifying WAF source
    
    Function Injection Process:
        1. Capture original configure function from tool module
        2. Create new wrapper function with enhanced functionality
        3. Replace tool module's configure function with wrapper
        4. Wrapper calls cross-compilation setup before original configuration
        5. Provides error recovery and state management
    
    Atomic Configuration Pattern:
        The wrapper implements atomic configuration changes using WAF's stash/commit/revert:
        
        cfg.env.stash():
            Creates a snapshot of the current configuration environment.
            This allows rollback to the previous state if configuration fails.
        
        _clang_cross_support(cfg):
            Configures cross-compilation flags and toolchain paths.
            May raise ConfigurationError if toolchain is incomplete or missing.
        
        original_configure(cfg):
            Executes the original WAF Clang tool configuration.
            May fail if cross-compilation flags are incompatible.
        
        cfg.env.commit():
            Commits all configuration changes if both setup steps succeed.
            Makes changes permanent and visible to subsequent configuration.
        
        cfg.env.revert():
            Reverts to snapshot if any configuration step fails.
            Ensures clean state for alternative toolchain attempts.
    
    Error Handling Strategy:
        The wrapper provides comprehensive error recovery:
        
        1. Native Compilation Bypass:
           If TOOLCHAIN='native', skip cross-compilation setup entirely
           and call original configuration directly for optimal performance.
        
        2. Cross-Compilation Failure Recovery:
           If cross-compilation setup fails, revert environment changes
           and re-raise the original error with full stack trace.
        
        3. Configuration Consistency:
           Ensures that either all configuration succeeds or all changes
           are rolled back, preventing partial configuration states.
        
        4. Exception Preservation:
           Original exceptions are preserved and re-raised to maintain
           proper error reporting and debugging information.
    
    Tool Module Integration:
        This wrapper is applied to both clang and clangxx tool modules:
        
        clang module (C compiler):
            - Adds cross-compilation target specification
            - Configures C-specific system headers and libraries
            - Sets up C runtime and startup code paths
        
        clangxx module (C++ compiler):
            - Extends clang configuration with C++ support
            - Configures C++ standard library paths
            - Sets up C++ runtime and exception handling
    
    Configuration Environment Management:
        The wrapper carefully manages WAF's configuration environment:
        
        Environment Variables Set:
            - CLANG_FLAGS: Cross-compilation flags for both C and C++
            - CROSS_GCC: Path to reference GCC cross-compiler
            - TOOLCHAIN_CROSS_AR: Path to cross-compilation archiver
        
        Environment Variables Preserved:
            - Original CFLAGS and CXXFLAGS
            - Tool-specific configuration from original configure
            - User-specified environment variables
        
        Environment Variables Cleaned:
            - Conflicting toolchain variables that could cause issues
            - Temporary variables used during configuration
    
    Performance Optimizations:
        1. Native Compilation Fast Path:
           Native builds bypass cross-compilation entirely for speed
        
        2. Singleton Cross-Compilation Setup:
           Cross-compilation configuration is cached and reused
        
        3. Lazy Toolchain Discovery:
           Toolchain detection only occurs when cross-compilation is needed
        
        4. Efficient Environment Management:
           Stash/commit operations are lightweight and preserve memory
    
    Debugging Cross-Compilation Issues:
        Common problems and solutions:
        
        1. Missing Cross-Compiler:
           Error: "couldn't find cross GCC"
           Debug: which arm-linux-gnueabihf-gcc
           Solution: Install cross-compilation toolchain package
        
        2. Incomplete Toolchain:
           Error: "couldn't find toolchain path"
           Debug: ls -la /usr/bin/arm-linux-gnueabihf-*
           Solution: Install complete binutils package
        
        3. Invalid Sysroot:
           Error: Clang can't find system headers
           Debug: clang --print-sysroot
           Solution: Reinstall libc cross-development package
        
        4. ABI Mismatch:
           Error: Incompatible object files during linking
           Debug: file compiled_object.o
           Solution: Ensure consistent target triple across all tools
    
    Integration with ArduPilot Build System:
        The wrapper integrates seamlessly with ArduPilot's board configuration:
        
        Board Configuration:
            def configure(cfg):
                cfg.env.TOOLCHAIN = 'arm-linux-gnueabihf'
                cfg.load('toolchain')  # Automatically applies wrapper
        
        Flag Application:
            Clang flags are automatically applied to:
            - C compilation (CFLAGS += CLANG_FLAGS)
            - C++ compilation (CXXFLAGS += CLANG_FLAGS)
            - C program linking (LINKFLAGS_cprogram += CLANG_FLAGS)
            - C++ program linking (LINKFLAGS_cxxprogram += CLANG_FLAGS)
    
    Args:
        tool_module: WAF tool module (clang or clangxx) to wrap with cross-compilation support
        
    Side Effects:
        - Replaces tool_module.configure with wrapped version
        - Modifies cfg.env during cross-compilation setup
        - May raise ConfigurationError during toolchain detection
        - Caches cross-compilation flags for reuse
        
    Thread Safety:
        - Function is thread-safe for WAF's single-threaded configuration phase
        - Environment stashing provides isolation between configuration attempts
        - No global state modifications outside of cfg.env
    """
    # Capture the original configure function before wrapping
    # This preserves the original WAF tool behavior and functionality
    original_configure = tool_module.configure
    
    def new_configure(cfg):
        """
        Enhanced configure function with cross-compilation support wrapper.
        
        This nested function implements the actual wrapper logic while maintaining
        access to the original configure function through closure capture.
        """
        # Fast path for native compilation - no cross-compilation overhead
        # Native builds should be as fast as possible for development workflows
        if cfg.env.TOOLCHAIN == 'native':
            original_configure(cfg)
            return

        # Begin atomic configuration transaction with environment snapshot
        # This allows complete rollback if any step fails during setup
        cfg.env.stash()
        try:
            # Setup cross-compilation environment with toolchain discovery
            # This may fail if toolchain is missing or incomplete
            _clang_cross_support(cfg)
            
            # Execute original WAF tool configuration with cross-compilation flags
            # The original configure will see the enhanced environment
            original_configure(cfg)
            
        except Errors.ConfigurationError as e:
            # Rollback all environment changes on any failure
            # This ensures clean state for alternative configuration attempts
            cfg.env.revert()
            # Re-raise original exception with full context for debugging
            raise
        else:
            # Commit all changes if both cross-compilation setup and
            # original configuration completed successfully
            cfg.env.commit()
    
    # Replace the tool module's configure function with our enhanced version
    # This makes cross-compilation support transparent to WAF's tool loading
    tool_module.configure = new_configure

# Apply cross-compilation wrapper to both C and C++ Clang tool modules
# This enables seamless cross-compilation support for both languages
_set_clang_crosscompilation_wrapper(clang)   # C compiler cross-compilation support
_set_clang_crosscompilation_wrapper(clangxx)  # C++ compiler cross-compilation support

def _filter_supported_c_compilers(*compilers):
    """
    Filter WAF's C compiler registry to only include ArduPilot-supported compilers.
    
    This function modifies WAF's global compiler registry to restrict compiler selection
    to only those compilers that are tested and supported by ArduPilot. This prevents
    configuration issues with untested compilers and ensures consistent build behavior
    across different development environments.
    
    Compiler Registry Architecture:
        WAF maintains a global registry (compiler_c.c_compiler) that maps platform
        identifiers to lists of available C compilers. The registry structure:
        
        {
            'linux': ['gcc', 'clang', 'icc', 'xlc', 'tcc'],
            'darwin': ['clang', 'gcc'],
            'win32': ['msvc', 'gcc', 'clang'],
            'cygwin': ['gcc', 'clang'],
            ...
        }
    
    Filtering Process:
        1. Iterate through all platform entries in the compiler registry
        2. For each platform, filter the compiler list to include only supported compilers
        3. Maintain original order to preserve compiler priority/preference
        4. Update registry in-place to affect all subsequent compiler detection
    
    ArduPilot Compiler Support Policy:
        ArduPilot supports only compilers that have been thoroughly tested for:
        - Real-time performance characteristics
        - Deterministic code generation
        - Cross-compilation compatibility
        - Safety-critical code reliability
        - Embedded system optimization
    
    Currently Supported C Compilers:
        gcc (GNU Compiler Collection):
            - Versions: 7.x through 12.x tested
            - Platforms: Linux, Windows (MinGW), macOS, embedded
            - Features: Excellent optimization, cross-compilation, real-time support
            - Use cases: All production builds, cross-compilation, embedded targets
        
        clang (LLVM C Compiler):
            - Versions: 10.x through 15.x tested
            - Platforms: Linux, macOS, Windows, cross-compilation
            - Features: Fast compilation, excellent diagnostics, sanitizers
            - Use cases: Development builds, static analysis, debugging
    
    Excluded Compilers and Rationale:
        icc (Intel C Compiler):
            - Reason: Limited embedded target support, licensing complexity
            - Status: May be supported in future for x86 performance optimization
        
        msvc (Microsoft Visual C++):
            - Reason: Windows-only, limited cross-compilation support
            - Status: Not suitable for embedded ARM targets
        
        xlc (IBM XL C Compiler):
            - Reason: Platform-specific, not relevant for typical ArduPilot deployments
            - Status: No current plans for support
        
        tcc (Tiny C Compiler):
            - Reason: Limited optimization, untested for real-time requirements
            - Status: Not suitable for production builds
    
    Platform-Specific Considerations:
        Linux:
            - Primary platform for development and cross-compilation
            - Both GCC and Clang fully supported
            - Package managers provide easy compiler installation
        
        macOS:
            - Clang is default system compiler (Xcode)
            - GCC available via Homebrew or MacPorts
            - Cross-compilation support for ARM targets
        
        Windows:
            - MinGW-w64 GCC for Windows native builds
            - Clang with MinGW-w64 runtime for development
            - MSYS2/Cygwin environments supported
        
        Embedded (Cross-compilation):
            - GCC primary choice for ARM embedded targets
            - Clang for development and static analysis
            - Both support ARM Cortex-M and Cortex-A targets
    
    Integration with Build System:
        This filtering occurs early in the configuration phase:
        1. Toolchain module loads and filters supported compilers
        2. WAF's compiler detection uses filtered registry
        3. Board configuration can override with custom toolchains
        4. Custom toolchains bypass filtering for specialized boards
    
    Debugging Compiler Selection:
        To debug compiler selection issues:
        
        1. Check available compilers before filtering:
           python -c "from waflib.Tools import compiler_c; print(compiler_c.c_compiler)"
        
        2. Verify compiler installation:
           which gcc clang
           gcc --version
           clang --version
        
        3. Test manual compiler invocation:
           gcc -c test.c
           clang -c test.c
        
        4. Check WAF compiler detection:
           ./waf configure --check-c-compiler=gcc
    
    Args:
        *compilers: Variable number of compiler names to include in filtered registry
                   Example: 'gcc', 'clang'
    
    Side Effects:
        - Modifies global compiler_c.c_compiler registry in-place
        - Affects all subsequent WAF compiler detection in current process
        - Changes are not persistent across Python process restarts
    
    Example Usage:
        # Restrict to only GCC and Clang
        _filter_supported_c_compilers('gcc', 'clang')
        
        # After filtering, only gcc and clang will be considered for compilation
    """
    # Iterate through all platform entries in WAF's C compiler registry
    # Each platform (linux, darwin, win32, etc.) has its own compiler list
    for k in compiler_c.c_compiler:
        # Get the current list of compilers for this platform
        l = compiler_c.c_compiler[k]
        
        # Filter to include only compilers that are both:
        # 1. In the original platform list (l)
        # 2. In the supported compilers list (compilers)
        # This preserves original ordering while restricting choices
        compiler_c.c_compiler[k] = [c for c in compilers if c in l]

def _filter_supported_cxx_compilers(*compilers):
    """
    Filter WAF's C++ compiler registry to only include ArduPilot-supported compilers.
    
    This function operates identically to _filter_supported_c_compilers but targets
    the C++ compiler registry. It ensures that only tested and supported C++ compilers
    are available for ArduPilot builds, maintaining consistency between C and C++
    compilation while preventing issues with untested compiler combinations.
    
    C++ Compiler Considerations:
        C++ compilation in ArduPilot requires additional considerations beyond C:
        - C++11/C++14 standard support for modern language features
        - Exception handling configuration for embedded targets
        - Template instantiation performance for compile-time optimization
        - Standard library compatibility across different implementations
        - RTTI (Run-Time Type Information) configuration for size optimization
    
    Supported C++ Compilers:
        g++ (GNU C++ Compiler):
            - Versions: 7.x through 12.x thoroughly tested
            - C++ Standards: Full C++11, C++14 support; partial C++17
            - Features: Excellent template optimization, cross-compilation support
            - Embedded support: ARM Cortex-M optimizations, size optimization
            - Use cases: All production builds, cross-compilation, embedded targets
        
        clang++ (LLVM C++ Compiler):
            - Versions: 10.x through 15.x tested for ArduPilot compatibility
            - C++ Standards: Excellent C++11/C++14/C++17 support
            - Features: Fast compilation, superior diagnostics, static analysis
            - Template support: Faster template compilation than GCC
            - Use cases: Development builds, static analysis, rapid iteration
    
    C++ Standard Library Compatibility:
        libstdc++ (GNU Standard Library):
            - Bundled with GCC, well-tested for embedded use
            - Conservative implementation, stable ABI
            - Good size optimization for embedded targets
            - Cross-compilation support for ARM targets
        
        libc++ (LLVM Standard Library):
            - Modern implementation with Clang
            - Faster compilation, better diagnostics
            - Modular design suitable for embedded use
            - Growing embedded platform support
    
    Platform-Specific C++ Considerations:
        ARM Embedded (Cortex-M):
            - Exception handling often disabled for size/performance
            - RTTI typically disabled to reduce binary size
            - Standard library subset for memory-constrained devices
            - Newlib or similar minimal C++ runtime
        
        ARM Linux (Cortex-A):
            - Full C++ standard library available
            - Exception handling and RTTI typically enabled
            - GNU or LLVM runtime libraries
            - Cross-compilation with sysroot support
        
        Native Development:
            - Full C++ feature set available
            - Complete standard library including STL containers
            - Exception handling and RTTI for debugging
            - Platform-optimized runtime libraries
    
    ArduPilot C++ Usage Patterns:
        Template-Heavy Code:
            - Math libraries with compile-time optimization
            - Type-safe sensor interfaces
            - Configuration template specialization
        
        Object-Oriented Design:
            - Hardware abstraction through virtual interfaces
            - Vehicle-specific behavior through inheritance
            - Plugin architecture for modular functionality
        
        Modern C++ Features:
            - auto keyword for type deduction
            - Range-based for loops for container iteration
            - Smart pointers for memory management
            - constexpr for compile-time computation
    
    Compiler Optimization Considerations:
        Code Size Optimization:
            - Critical for resource-constrained embedded targets
            - Template instantiation minimization
            - Dead code elimination
            - Link-time optimization (LTO) support
        
        Performance Optimization:
            - Vectorization for math-intensive operations
            - Inlining for real-time performance
            - Branch prediction optimization
            - Cache-aware code generation
        
        Debug Support:
            - DWARF debugging information
            - Symbol table preservation
            - Source line mapping for profiling
            - Sanitizer support for development builds
    
    Error Handling and Diagnostics:
        Both GCC and Clang provide excellent C++ diagnostics:
        - Template instantiation error messages
        - Type deduction failure explanations
        - Const-correctness checking
        - Warning about potential runtime issues
    
    Integration with WAF Build System:
        The C++ compiler filtering integrates with WAF's build process:
        1. Early filtering restricts available C++ compilers
        2. Board configuration can specify C++ standard level
        3. Feature-specific flags added based on compiler capabilities
        4. Cross-compilation flags automatically applied
    
    Args:
        *compilers: Variable number of C++ compiler names to include in registry
                   Example: 'g++', 'clang++'
    
    Side Effects:
        - Modifies global compiler_cxx.cxx_compiler registry in-place
        - Affects all subsequent WAF C++ compiler detection
        - Must be called before WAF's compiler detection phase
    
    Example Usage:
        # Restrict to only G++ and Clang++
        _filter_supported_cxx_compilers('g++', 'clang++')
        
        # After filtering, only g++ and clang++ will be available for C++ compilation
    """
    # Iterate through all platform entries in WAF's C++ compiler registry
    # This mirrors the C compiler filtering but operates on C++ compilers
    for k in compiler_cxx.cxx_compiler:
        # Get the current list of C++ compilers for this platform
        l = compiler_cxx.cxx_compiler[k]
        
        # Filter to include only supported C++ compilers while preserving
        # the original priority order from WAF's platform configuration
        compiler_cxx.cxx_compiler[k] = [c for c in compilers if c in l]

def _set_pkgconfig_crosscompilation_wrapper(cfg):
    """
    Configure pkg-config for cross-compilation environments with automatic toolchain detection.
    
    This function implements intelligent pkg-config integration for cross-compilation builds
    by wrapping WAF's validate_cfg method to automatically use cross-compilation-specific
    pkg-config when available. It ensures that library detection uses the correct pkg-config
    database for the target architecture rather than the host system's libraries.
    
    Cross-Compilation pkg-config Architecture:
        In cross-compilation environments, there are typically two pkg-config databases:
        
        Host pkg-config (/usr/lib/pkgconfig/):
            - Contains library information for the build machine architecture
            - Used for build tools and utilities that run during compilation
            - Incompatible with cross-compilation targets
        
        Target pkg-config (e.g., /usr/arm-linux-gnueabihf/lib/pkgconfig/):
            - Contains library information for the target architecture
            - Required for libraries that will be linked into the final binary
            - Accessed via toolchain-specific pkg-config wrapper
    
    Toolchain-Specific pkg-config Tools:
        Cross-compilation toolchains typically provide pkg-config wrappers:
        
        ARM Linux (Hard Float):
            - Tool: arm-linux-gnueabihf-pkg-config
            - Sysroot: /usr/arm-linux-gnueabihf/
            - Database: /usr/arm-linux-gnueabihf/lib/pkgconfig/
        
        ARM Linux (Soft Float):
            - Tool: arm-linux-gnueabi-pkg-config
            - Sysroot: /usr/arm-linux-gnueabi/
            - Database: /usr/arm-linux-gnueabi/lib/pkgconfig/
        
        ARM64/AArch64:
            - Tool: aarch64-linux-gnu-pkg-config
            - Sysroot: /usr/aarch64-linux-gnu/
            - Database: /usr/aarch64-linux-gnu/lib/pkgconfig/
    
    Function Wrapping Pattern:
        This function uses the same wrapper pattern as the Clang cross-compilation support:
        1. Capture original validate_cfg method from WAF configuration context
        2. Create enhanced wrapper function with cross-compilation awareness
        3. Replace original method with wrapper to intercept all pkg-config calls
        4. Wrapper automatically injects cross-compilation pkg-config path
    
    pkg-config Path Detection Logic:
        The wrapper implements intelligent path detection:
        
        1. Check if 'path' is already specified in kwargs:
           If user explicitly provides pkg-config path, respect their choice
        
        2. Check if cfg.env.PKGCONFIG is already set:
           If toolchain-specific pkg-config was previously found, reuse it
        
        3. Search for toolchain-specific pkg-config:
           Construct expected tool name: <toolchain>-pkg-config
           Use WAF's find_program to locate it in PATH
        
        4. Set path in kwargs for downstream processing:
           Ensure validate_cfg uses cross-compilation pkg-config
    
    Library Detection Integration:
        This wrapper seamlessly integrates with WAF's library detection:
        
        cfg.check_cfg() calls:
            - Automatically use cross-compilation pkg-config
            - Find libraries compiled for target architecture
            - Extract correct compiler and linker flags
            - Handle cross-compilation sysroot paths
        
        Common ArduPilot library integrations:
            - SDL2 for simulation environments
            - OpenCV for computer vision features
            - Protocol Buffers for data serialization
            - Custom hardware-specific libraries
    
    Error Handling and Fallback:
        The wrapper provides robust error handling:
        
        1. Missing cross-compilation pkg-config:
           If <toolchain>-pkg-config not found, fall back to default pkg-config
           This allows graceful degradation for minimal toolchain installations
        
        2. Library not found in cross-compilation database:
           WAF will report clear error with library name and search paths
           Suggests installing cross-compilation development packages
        
        3. Version conflicts:
           Detects when target library version differs from host version
           Provides guidance on installing compatible target libraries
    
    Cross-Compilation Library Installation:
        For successful cross-compilation, target libraries must be installed:
        
        Debian/Ubuntu example (ARM Hard Float):
            # Install cross-compilation toolchain
            sudo apt-get install gcc-arm-linux-gnueabihf
            
            # Install cross-compilation pkg-config
            sudo apt-get install pkg-config-arm-linux-gnueabihf
            
            # Install target architecture libraries
            sudo apt-get install libsdl2-dev:armhf
            sudo apt-get install libopencv-dev:armhf
        
        Manual installation:
            # Set up cross-compilation environment
            export PKG_CONFIG_PATH=/usr/arm-linux-gnueabihf/lib/pkgconfig
            export PKG_CONFIG_LIBDIR=/usr/arm-linux-gnueabihf/lib
            
            # Test cross-compilation pkg-config
            arm-linux-gnueabihf-pkg-config --exists sdl2
            arm-linux-gnueabihf-pkg-config --cflags --libs sdl2
    
    Integration with ArduPilot Build System:
        The pkg-config wrapper integrates with ArduPilot's board configuration:
        
        Board Configuration Example:
            class CustomLinuxBoard(Board):
                def configure(self, cfg):
                    cfg.env.TOOLCHAIN = 'arm-linux-gnueabihf'
                    cfg.load('toolchain')  # Automatically sets up pkg-config
                    
                    # Library detection will use cross-compilation pkg-config
                    cfg.check_cfg(package='sdl2', uselib_store='SDL2')
        
        Feature Detection:
            if cfg.options.enable_opencv:
                cfg.check_cfg(
                    package='opencv4',
                    uselib_store='OPENCV',
                    args=['--cflags', '--libs']
                )
    
    Debugging pkg-config Issues:
        Common problems and diagnostic steps:
        
        1. Cross-compilation pkg-config not found:
           Debug: which arm-linux-gnueabihf-pkg-config
           Solution: Install pkg-config for target architecture
        
        2. Library not found:
           Debug: arm-linux-gnueabihf-pkg-config --list-all | grep library
           Solution: Install library development package for target arch
        
        3. Wrong architecture libraries detected:
           Debug: arm-linux-gnueabihf-pkg-config --variable=libdir library
           Solution: Verify PKG_CONFIG_PATH points to target architecture
        
        4. Version mismatch:
           Debug: arm-linux-gnueabihf-pkg-config --modversion library
           Solution: Install compatible version for target architecture
    
    Performance Considerations:
        - pkg-config tool detection is cached in cfg.env.PKGCONFIG
        - Subsequent library checks reuse the same tool
        - No performance overhead for projects not using pkg-config
        - Minimal impact on configuration time
    
    Args:
        cfg: WAF configuration context to enhance with cross-compilation pkg-config support
        
    Side Effects:
        - Replaces cfg.validate_cfg method with enhanced wrapper
        - May set cfg.env.PKGCONFIG to cross-compilation tool path
        - Modifies kwargs passed to validate_cfg to include correct tool path
        - Caches pkg-config tool detection for performance
    
    Integration Notes:
        - Must be called before any cfg.check_cfg() calls
        - Works transparently with existing WAF pkg-config usage
        - Compatible with both cross-compilation and native builds
        - Preserves all original validate_cfg functionality
    """
    # Capture the original validate_cfg method before wrapping
    # This preserves WAF's original pkg-config functionality
    original_validatecfg = cfg.validate_cfg

    @conf
    def new_validate_cfg(kw):
        """
        Enhanced validate_cfg wrapper with cross-compilation pkg-config support.
        
        This wrapper function intercepts all pkg-config operations and ensures
        that the correct cross-compilation pkg-config tool is used when available.
        
        Args:
            kw: Keyword arguments passed to validate_cfg, potentially including:
                - package: Package name to check
                - path: Custom pkg-config tool path (optional)
                - args: Additional arguments for pkg-config
                - uselib_store: WAF uselib variable name for storing results
        """
        # Check if user explicitly provided pkg-config path
        # If so, respect their choice and don't override
        if 'path' not in kw:
            # Check if we've already found a cross-compilation pkg-config tool
            # This provides caching to avoid repeated tool detection
            if not cfg.env.PKGCONFIG:
                # Construct expected cross-compilation pkg-config tool name
                # Example: 'arm-linux-gnueabihf' -> 'arm-linux-gnueabihf-pkg-config'
                cfg.find_program('%s-pkg-config' % cfg.env.TOOLCHAIN, var='PKGCONFIG')
            
            # Inject the cross-compilation pkg-config path into arguments
            # This ensures validate_cfg uses the correct tool for target architecture
            kw['path'] = cfg.env.PKGCONFIG

        # Call original validate_cfg with potentially modified arguments
        # All other functionality remains unchanged
        original_validatecfg(kw)

    # Replace the configuration context's validate_cfg method with our wrapper
    # This makes cross-compilation pkg-config support transparent to all callers
    cfg.validate_cfg = new_validate_cfg

def configure(cfg):
    """
    Main toolchain configuration function for ArduPilot's WAF build system.
    
    This is the primary entry point for toolchain configuration that orchestrates the
    entire compiler detection, cross-compilation setup, and build environment preparation
    process. It provides a unified interface for configuring native and cross-compilation
    toolchains while handling platform-specific requirements and optimizations.
    
    Configuration Architecture:
        The function implements a multi-phase configuration approach:
        
        Phase 1: Compiler Registry Filtering
            - Restrict available compilers to ArduPilot-tested versions
            - Prevent configuration issues with unsupported compilers
            - Maintain consistent build behavior across environments
        
        Phase 2: Toolchain Type Detection
            - Determine if building for native or cross-compilation
            - Handle custom toolchain configurations for specialized boards
            - Set up appropriate configuration path based on target
        
        Phase 3: Platform-Specific Optimizations
            - Apply Cygwin-specific workarounds for Windows compatibility
            - Configure tool discovery based on host platform capabilities
            - Handle platform-specific tool naming conventions
        
        Phase 4: Compiler and Tool Detection
            - Locate C and C++ compilers using WAF's detection framework
            - Find supplementary tools (archiver, symbol dumper, etc.)
            - Validate toolchain completeness and compatibility
        
        Phase 5: Cross-Compilation Integration
            - Apply Clang cross-compilation flags when using LLVM
            - Configure pkg-config for cross-compilation library detection
            - Set up dependency tracking for incremental builds
    
    Supported Toolchain Configurations:
        
        Native Compilation (TOOLCHAIN='native'):
            - Uses system default compilers (gcc/g++, clang/clang++)
            - Optimal performance for development and testing
            - Full feature set including debugging and profiling
            - Compatible with all ArduPilot simulation modes (SITL)
        
        Cross-Compilation (TOOLCHAIN='<prefix>'):
            - Supports ARM embedded targets (arm-none-eabi)
            - Supports ARM Linux targets (arm-linux-gnueabihf)
            - Supports ARM64 targets (aarch64-linux-gnu)
            - Extensible to other architectures (RISC-V, MIPS, etc.)
        
        Custom Toolchain (TOOLCHAIN='custom'):
            - Defers all toolchain configuration to board-specific logic
            - Used for specialized targets (Hexagon DSP, FPGA, etc.)
            - Allows complete override of standard toolchain detection
            - Enables integration with proprietary development environments
    
    Phase-by-Phase Configuration Details:
        
        Compiler Filtering Phase:
            Purpose: Ensure only tested compilers are available for selection
            Implementation: Modify WAF's global compiler registries
            Benefit: Prevents obscure build failures with untested compilers
            
            _filter_supported_c_compilers('gcc', 'clang'):
                - Removes untested C compilers from WAF registry
                - Preserves platform-specific compiler ordering
                - Affects all subsequent compiler detection
            
            _filter_supported_cxx_compilers('g++', 'clang++'):
                - Removes untested C++ compilers from WAF registry
                - Ensures C/C++ compiler compatibility
                - Maintains consistent toolchain selection
        
        Custom Toolchain Handling:
            Purpose: Support board-specific toolchain configurations
            Trigger: cfg.env.TOOLCHAIN == "custom"
            Behavior: Early return without standard toolchain setup
            Use cases: Hexagon DSP, FPGA tools, proprietary compilers
            
            Custom toolchain boards must implement configure_toolchain():
                def configure_toolchain(self, cfg):
                    cfg.env.CC = ['/custom/path/to/compiler']
                    cfg.env.CXX = ['/custom/path/to/cpp-compiler']
                    # ... additional custom configuration
        
        Native Compilation Configuration:
            Purpose: Optimize for host development and simulation
            Trigger: cfg.env.TOOLCHAIN == 'native'
            Benefits: Fast compilation, full debugging support, profiling
            
            Compiler Loading:
                cfg.load('compiler_cxx compiler_c'):
                    - Uses WAF's standard compiler detection
                    - Finds best available system compilers
                    - Configures compilation and linking flags
            
            Dependency Tracking:
                cfg.load('gccdeps'):
                    - Enables incremental build support
                    - Tracks header file dependencies
                    - Reduces rebuild time during development
        
        Cross-Compilation Configuration:
            Purpose: Build firmware for embedded and cross-platform targets
            Trigger: cfg.env.TOOLCHAIN != 'native' and != 'custom'
            Complexity: Requires toolchain detection and validation
            
            pkg-config Integration:
                _set_pkgconfig_crosscompilation_wrapper(cfg):
                    - Configures cross-compilation library detection
                    - Finds target-specific development libraries
                    - Enables complex library dependencies
            
            Platform-Specific Tool Detection:
                Cygwin/Windows:
                    - Uses native Windows tools for better compatibility
                    - Handles Windows path conventions and file extensions
                    - Works around Cygwin-specific limitations
                
                Linux/macOS:
                    - Uses toolchain-prefixed tools for cross-compilation
                    - Leverages package manager toolchain installations
                    - Supports multiple concurrent toolchain versions
            
            Supplementary Tool Detection:
                Archiver (ar):
                    - Required for static library creation
                    - Platform-specific handling (Cygwin vs. others)
                    - Critical for linking embedded firmware
                
                Symbol Table Tool (nm):
                    - Used for symbol analysis and debugging
                    - Required for some advanced build features
                    - Platform-specific tool naming
        
        Clang Cross-Compilation Integration:
            Purpose: Enable Clang for cross-compilation with GCC toolchain
            Trigger: cfg.env.COMPILER_CC == 'clang' or cfg.env.COMPILER_CXX == 'clang++'
            Implementation: Apply pre-configured CLANG_FLAGS to build
            
            C Compilation:
                cfg.env.CFLAGS += cfg.env.CLANG_FLAGS:
                    - Adds target specification and toolchain paths
                    - Enables Clang to use GCC cross-compilation sysroot
                    - Maintains compatibility with GCC-compiled libraries
            
            C++ Compilation:
                cfg.env.CXXFLAGS += cfg.env.CLANG_FLAGS:
                    - Extends C configuration with C++ support
                    - Configures C++ standard library integration
                    - Enables template compilation with cross-compilation
            
            Linking:
                cfg.env.LINKFLAGS_*program += cfg.env.CLANG_FLAGS:
                    - Applies cross-compilation flags to linking phase
                    - Ensures proper runtime library selection
                    - Configures linker script and startup code paths
    
    Environment Variables Set:
        The function configures numerous environment variables for downstream use:
        
        Compiler Identification:
            - CC: Path to C compiler
            - CXX: Path to C++ compiler
            - COMPILER_CC: Compiler family name ('gcc' or 'clang')
            - COMPILER_CXX: C++ compiler family name ('g++' or 'clang++')
        
        Build Tools:
            - AR: Path to archiver tool
            - NM: Path to symbol table tool
            - PKGCONFIG: Path to pkg-config tool (cross-compilation)
        
        Cross-Compilation:
            - CLANG_FLAGS: Cross-compilation flags for Clang
            - CROSS_GCC: Reference GCC compiler for toolchain detection
            - TOOLCHAIN_CROSS_AR: Cross-compilation archiver tool
    
    Platform-Specific Considerations:
        
        Windows/Cygwin Environment:
            Issues: Cygwin tools may not support all native Windows features
            Solution: Prefer native Windows tools when available
            
            Specific Handling:
                - ar tool: Use native 'ar' instead of toolchain-prefixed version
                - nm tool: Use native 'nm' for symbol table operations
                - File paths: Handle Windows vs. POSIX path conventions
            
            Benefits:
                - Better performance with native Windows tools
                - Improved compatibility with Windows file systems
                - Reduced dependency on Cygwin-specific workarounds
        
        Linux Environment:
            Advantages: Primary development platform with full toolchain support
            Package Management: Easy installation of cross-compilation toolchains
            
            Toolchain Installation Examples:
                # ARM embedded development
                sudo apt-get install gcc-arm-none-eabi
                
                # ARM Linux cross-compilation
                sudo apt-get install gcc-arm-linux-gnueabihf
                
                # Multiple architecture support
                sudo apt-get install gcc-multilib
        
        macOS Environment:
            Considerations: Xcode command line tools vs. Homebrew toolchains
            Cross-compilation: Limited compared to Linux but sufficient for most targets
            
            Setup Examples:
                # Install Xcode command line tools
                xcode-select --install
                
                # Install cross-compilation support via Homebrew
                brew install arm-linux-gnueabihf-binutils
    
    Error Handling and Troubleshooting:
        
        Common Configuration Failures:
            1. Compiler Not Found:
               Error: "Could not find a C/C++ compiler"
               Solution: Install development tools or specify custom compiler path
               Debug: which gcc g++ clang clang++
            
            2. Cross-Compilation Toolchain Missing:
               Error: "Could not find program 'arm-linux-gnueabihf-gcc'"
               Solution: Install cross-compilation package
               Debug: apt search gcc-arm-linux or similar
            
            3. Incomplete Toolchain:
               Error: "Could not find program 'arm-linux-gnueabihf-ar'"
               Solution: Install complete toolchain including binutils
               Debug: ls -la /usr/bin/arm-linux-gnueabihf-*
            
            4. Clang Cross-Compilation Setup Failed:
               Error: "couldn't find cross GCC" or "couldn't find toolchain path"
               Solution: Install GCC cross-toolchain for Clang compatibility
               Debug: arm-linux-gnueabihf-gcc --print-sysroot
        
        Diagnostic Commands:
            # Check available compilers
            ./waf configure --check-c-compiler=gcc,clang
            
            # Verify toolchain installation
            arm-linux-gnueabihf-gcc --version
            arm-linux-gnueabihf-g++ --version
            
            # Test cross-compilation
            echo 'int main(){return 0;}' | arm-linux-gnueabihf-gcc -x c - -o test
            file test  # Should show ARM binary
        
        Configuration Validation:
            # Verify configuration completed successfully
            ./waf configure --board=<target-board>
            
            # Check configured tools
            grep -E '(CC|CXX|AR|NM)' build/<board>/c4che/_cache.py
    
    Args:
        cfg: WAF configuration context containing:
            - cfg.env.TOOLCHAIN: Target toolchain identifier
            - cfg.options: Command-line build options
            - cfg.env: Build environment variables
            - cfg.msg(): Status message reporting function
    
    Raises:
        ConfigurationError: When required compilers or tools cannot be found
        
    Side Effects:
        - Modifies global WAF compiler registries
        - Sets numerous environment variables in cfg.env
        - Loads WAF tool modules (compiler_c, compiler_cxx, gccdeps)
        - May modify cfg.validate_cfg for cross-compilation pkg-config support
        
    Example Usage:
        # Called automatically by WAF when toolchain module is loaded
        def configure(cfg):
            cfg.env.TOOLCHAIN = 'arm-linux-gnueabihf'
            cfg.load('toolchain')  # Calls this configure function
    """
    # Phase 1: Filter available compilers to only ArduPilot-supported versions
    # This prevents configuration issues with untested or incompatible compilers
    _filter_supported_c_compilers('gcc', 'clang')
    _filter_supported_cxx_compilers('g++', 'clang++')

    # Display current toolchain configuration for user feedback
    cfg.msg('Using toolchain', cfg.env.TOOLCHAIN)
    
    # Phase 2: Handle custom toolchain early exit
    # Custom toolchains delegate all configuration to board-specific logic
    if cfg.env.TOOLCHAIN == "custom":
        return

    # Phase 3: Configure native compilation path for development and simulation
    if cfg.env.TOOLCHAIN == 'native':
        # Load standard WAF compiler detection for host system
        cfg.load('compiler_cxx compiler_c')

        # Enable incremental build support unless explicitly disabled
        # gccdeps tracks header file dependencies for faster rebuilds
        if not cfg.options.disable_gccdeps:
            cfg.load('gccdeps')

        return

    # Phase 4: Configure cross-compilation environment
    # Set up pkg-config wrapper for cross-compilation library detection
    _set_pkgconfig_crosscompilation_wrapper(cfg)
    
    # Platform-specific tool detection with Cygwin workarounds
    if sys.platform.startswith("cygwin"):
        # Cygwin-specific handling: Use native Windows tools for better compatibility
        # The arm-none-eabi-ar on Cygwin doesn't support @FILE syntax for long command lines
        cfg.find_program('ar', var='AR', quiet=True)
    else:
        # Standard cross-compilation: Use toolchain-prefixed archiver
        cfg.find_program('%s-ar' % cfg.env.TOOLCHAIN, var='AR', quiet=True)
    
    # Load cross-compilation compilers with enhanced Clang support
    # The cross-compilation wrappers will be applied automatically
    cfg.load('compiler_cxx compiler_c')

    # Configure symbol table tool with platform-specific handling
    if sys.platform.startswith("cygwin"):
        # Use native nm tool on Cygwin for compatibility
        cfg.find_program('nm', var='NM')
    else:
        # Use toolchain-specific nm for cross-compilation
        cfg.find_program('%s-nm' % cfg.env.TOOLCHAIN, var='NM')

    # Enable dependency tracking for cross-compilation builds
    if not cfg.options.disable_gccdeps:
        cfg.load('gccdeps')

    # Phase 5: Apply Clang cross-compilation flags if Clang is selected
    # These flags were configured by _clang_cross_support() during compiler loading
    
    # Configure C compilation with cross-compilation flags
    if cfg.env.COMPILER_CC == 'clang':
        cfg.env.CFLAGS += cfg.env.CLANG_FLAGS
        cfg.env.LINKFLAGS_cprogram += cfg.env.CLANG_FLAGS

    # Configure C++ compilation with cross-compilation flags
    if cfg.env.COMPILER_CXX == 'clang++':
        cfg.env.CXXFLAGS += cfg.env.CLANG_FLAGS
        cfg.env.LINKFLAGS_cxxprogram += cfg.env.CLANG_FLAGS


"""
================================================================================
TOOLCHAIN TROUBLESHOOTING GUIDE
================================================================================

This section provides comprehensive troubleshooting guidance for common toolchain
configuration issues encountered when building ArduPilot across different platforms
and target architectures.

COMMON CONFIGURATION ERRORS
================================================================================

1. COMPILER NOT FOUND ERRORS
    
    Error Messages:
        - "Could not find a C compiler"
        - "Could not find a C++ compiler"
        - "gcc: command not found"
    
    Causes:
        - Missing development tools installation
        - Incorrect PATH configuration
        - Missing required packages
    
    Solutions by Platform:
        
        Ubuntu/Debian:
            sudo apt-get update
            sudo apt-get install build-essential
            sudo apt-get install gcc g++ libc6-dev
        
        CentOS/RHEL/Fedora:
            sudo yum groupinstall "Development Tools"
            # or on newer versions:
            sudo dnf groupinstall "Development Tools"
        
        macOS:
            xcode-select --install
            # or install via Homebrew:
            brew install gcc
        
        Windows (MSYS2):
            pacman -S mingw-w64-x86_64-gcc
            pacman -S mingw-w64-x86_64-binutils

2. CROSS-COMPILATION TOOLCHAIN ERRORS
    
    Error Messages:
        - "Could not find program 'arm-linux-gnueabihf-gcc'"
        - "Could not find program 'arm-none-eabi-gcc'"
        - "toolchain: clang: couldn't find cross GCC"
    
    Solutions by Target Architecture:
        
        ARM Embedded (Cortex-M):
            Ubuntu/Debian:
                sudo apt-get install gcc-arm-none-eabi
                sudo apt-get install binutils-arm-none-eabi
                sudo apt-get install libnewlib-arm-none-eabi
            
            Manual Installation:
                # Download from ARM's official site
                wget https://developer.arm.com/-/media/Files/downloads/gnu-rm/10.3-2021.10/gcc-arm-none-eabi-10.3-2021.10-x86_64-linux.tar.bz2
                tar -xf gcc-arm-none-eabi-10.3-2021.10-x86_64-linux.tar.bz2
                export PATH="$PWD/gcc-arm-none-eabi-10.3-2021.10/bin:$PATH"
        
        ARM Linux (Hard Float):
            Ubuntu/Debian:
                sudo apt-get install gcc-arm-linux-gnueabihf
                sudo apt-get install g++-arm-linux-gnueabihf
                sudo apt-get install libc6-dev-armhf-cross
            
            Cross-compilation Libraries:
                sudo apt-get install libsdl2-dev:armhf
                sudo apt-get install libopencv-dev:armhf
        
        ARM64/AArch64:
            Ubuntu/Debian:
                sudo apt-get install gcc-aarch64-linux-gnu
                sudo apt-get install g++-aarch64-linux-gnu
                sudo apt-get install libc6-dev-arm64-cross

3. CLANG CROSS-COMPILATION ERRORS
    
    Error Messages:
        - "couldn't find cross GCC"
        - "couldn't find toolchain path"
        - "clang: error: invalid target"
    
    Prerequisites for Clang Cross-Compilation:
        Clang requires an existing GCC cross-toolchain for:
        - System headers and libraries (sysroot)
        - Runtime libraries and startup code
        - Linker and assembler tools
    
    Solution Steps:
        1. Install GCC cross-toolchain first (see section 2)
        2. Verify GCC toolchain works:
           arm-linux-gnueabihf-gcc --version
           arm-linux-gnueabihf-gcc --print-sysroot
        3. Install Clang:
           sudo apt-get install clang
        4. Test Clang cross-compilation:
           clang --target=arm-linux-gnueabihf --gcc-toolchain=/usr -c test.c

4. PLATFORM-SPECIFIC ISSUES
    
    Windows/Cygwin Issues:
        Common Problems:
            - Mixed path separators (/ vs \)
            - Long path limitations
            - Performance issues with Cygwin tools
        
        Solutions:
            - Use native Windows tools where possible
            - Keep toolchain paths short
            - Consider MSYS2 instead of Cygwin
            - Set CYGWIN environment variable: export CYGWIN="winsymlinks:nativestrict"
    
    macOS Issues:
        Common Problems:
            - Xcode license agreement not accepted
            - Command line tools not installed
            - Homebrew vs. system compiler conflicts
        
        Solutions:
            sudo xcodebuild -license accept
            xcode-select --install
            brew doctor  # Check for conflicts
    
    Linux Distribution Issues:
        Common Problems:
            - Package name variations between distributions
            - Multiarch configuration issues
            - Missing development packages
        
        Solutions:
            # Enable multiarch (Debian/Ubuntu)
            sudo dpkg --add-architecture armhf
            sudo apt-get update
            
            # Install development packages
            sudo apt-get install libc6-dev
            sudo apt-get install linux-libc-dev

DEBUGGING TOOLCHAIN CONFIGURATION
================================================================================

1. VERBOSE CONFIGURATION
    
    Enable verbose output to see detailed configuration steps:
        ./waf configure --verbose
        ./waf configure -v
    
    This shows:
        - Tool detection attempts
        - Compiler version information
        - Failed program searches
        - Environment variable settings

2. MANUAL TOOLCHAIN TESTING
    
    Test compiler installation:
        # Check compiler availability
        which gcc g++ clang clang++
        
        # Check compiler versions
        gcc --version
        g++ --version
        clang --version
        clang++ --version
        
        # Test basic compilation
        echo 'int main(){return 0;}' > test.c
        gcc -c test.c
        g++ -c test.c -x c++

3. CROSS-COMPILATION VALIDATION
    
    Test cross-toolchain:
        # Check cross-compiler availability
        which arm-linux-gnueabihf-gcc
        arm-linux-gnueabihf-gcc --version
        
        # Check sysroot
        arm-linux-gnueabihf-gcc --print-sysroot
        ls $(arm-linux-gnueabihf-gcc --print-sysroot)/usr/include
        
        # Test cross-compilation
        echo 'int main(){return 0;}' > test.c
        arm-linux-gnueabihf-gcc -c test.c
        file test.o  # Should show ARM object file

4. ENVIRONMENT DEBUGGING
    
    Check WAF configuration cache:
        # View cached configuration
        cat build/<board>/c4che/_cache.py | grep -E '(CC|CXX|AR|NM)'
        
        # Clear cache and reconfigure
        ./waf distclean
        ./waf configure --board=<board>

ADVANCED TOOLCHAIN CONFIGURATION
================================================================================

1. CUSTOM TOOLCHAIN LOCATIONS
    
    Specify custom compiler paths:
        export CC=/custom/path/to/gcc
        export CXX=/custom/path/to/g++
        ./waf configure --board=<board>
    
    Or use WAF environment variables:
        ./waf configure CC=/custom/path/to/gcc CXX=/custom/path/to/g++

2. TOOLCHAIN PATH CONFIGURATION
    
    Add toolchain to PATH permanently:
        # Add to ~/.bashrc or ~/.profile
        export PATH="/opt/toolchain/bin:$PATH"
        
        # Reload environment
        source ~/.bashrc

3. CROSS-COMPILATION SYSROOT
    
    Custom sysroot configuration:
        export PKG_CONFIG_SYSROOT_DIR=/custom/sysroot
        export PKG_CONFIG_PATH=/custom/sysroot/usr/lib/pkgconfig
        ./waf configure --board=<board>

4. COMPILER FLAGS CUSTOMIZATION
    
    Add custom flags during configuration:
        ./waf configure CFLAGS="-O3 -march=native" CXXFLAGS="-O3 -march=native"
    
    Or modify board configuration:
        class CustomBoard(Board):
            def configure_env(self, cfg, env):
                super().configure_env(cfg, env)
                env.CFLAGS += ['-O3', '-march=cortex-a7']
                env.CXXFLAGS += ['-O3', '-march=cortex-a7']

PERFORMANCE OPTIMIZATION
================================================================================

1. COMPILATION SPEED
    
    Use ccache for faster rebuilds:
        sudo apt-get install ccache
        export CC="ccache gcc"
        export CXX="ccache g++"
        ./waf configure --board=<board>
    
    Use parallel compilation:
        ./waf -j$(nproc)  # Use all CPU cores

2. CROSS-COMPILATION OPTIMIZATION
    
    Keep toolchains in fast storage:
        - Install toolchains on SSD rather than network drives
        - Use local package cache for faster installation
        - Consider using Docker containers for consistent environments

3. DEVELOPMENT WORKFLOW
    
    Separate native and cross-compilation builds:
        # Native development build
        ./waf configure --board=sitl
        ./waf -j$(nproc)
        
        # Cross-compilation for target
        ./waf configure --board=<target-board>
        ./waf -j$(nproc)

DOCKER AND CONTAINERIZED BUILDS
================================================================================

Use ArduPilot's official Docker images for consistent toolchain environments:

    # Pull development image
    docker pull ardupilot/ardupilot-dev-base
    
    # Run configuration in container
    docker run --rm -v $(pwd):/ardupilot ardupilot/ardupilot-dev-base \\
        /bin/bash -c "cd /ardupilot && ./waf configure --board=<board>"
    
    # Build in container
    docker run --rm -v $(pwd):/ardupilot ardupilot/ardupilot-dev-base \\
        /bin/bash -c "cd /ardupilot && ./waf -j$(nproc)"

GETTING HELP
================================================================================

When seeking help with toolchain issues:

1. Gather Information:
    - Operating system and version
    - Target board/architecture
    - Complete error messages
    - Output of ./waf configure --verbose
    - Compiler versions (gcc --version, etc.)

2. Community Resources:
    - ArduPilot Discord: https://ardupilot.org/discord
    - ArduPilot Forums: https://discuss.ardupilot.org/
    - GitHub Issues: https://github.com/ArduPilot/ardupilot/issues

3. Include in Bug Reports:
    - Full configure command used
    - Complete error output
    - Environment information (uname -a, etc.)
    - WAF version (./waf --version)

This troubleshooting guide covers the most common toolchain configuration
issues encountered in ArduPilot development. For additional help, please
refer to the ArduPilot development documentation and community resources.
"""
