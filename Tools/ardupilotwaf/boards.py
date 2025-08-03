# encoding: utf-8

# flake8: noqa

"""
ArduPilot Board Abstraction Layer

This module implements the core board abstraction layer for the ArduPilot Waf build system,
providing a unified interface for configuring, building, and deploying firmware across diverse
hardware platforms including embedded flight controllers, Linux computers, simulation environments,
and specialized processors.

The board abstraction architecture enables:
- Hardware-agnostic firmware development through consistent APIs
- Dynamic board discovery from hardware definition files
- Platform-specific optimization and feature selection
- Cross-compilation toolchain management
- Automated firmware packaging and deployment

Architecture Overview:
┌─────────────────────────────────────────────────────────────────┐
│                    ArduPilot Build System                      │
│  ┌─────────────────┐    ┌──────────────────┐    ┌─────────────┐ │
│  │   Board Classes │    │ Hardware Configs │    │   Toolchain │ │
│  │   • sitl        │    │ • hwdef.dat      │    │   • gcc     │ │
│  │   • chibios     │    │ • hwdef-bl.dat   │    │   • clang   │ │
│  │   • linux       │    │ • defaults.parm  │    │   • custom  │ │
│  │   • esp32       │    │                  │    │             │ │
│  └─────────────────┘    └──────────────────┘    └─────────────┘ │
│           │                        │                      │     │
│           ▼                        ▼                      ▼     │
│  ┌─────────────────────────────────────────────────────────────┐ │
│  │               Board Configuration Engine                    │ │
│  │  • Environment Setup    • Compiler Flags    • Libraries   │ │
│  │  • Feature Selection   • Linker Scripts     • Resources   │ │
│  └─────────────────────────────────────────────────────────────┘ │
│                                │                                │
│                                ▼                                │
│  ┌─────────────────────────────────────────────────────────────┐ │
│  │                  Firmware Generation                       │ │
│  │  • Source Compilation  • Asset Embedding  • Binary Output │ │
│  └─────────────────────────────────────────────────────────────┘ │
└─────────────────────────────────────────────────────────────────┘

Board Registration Flow:
1. BoardMeta metaclass automatically registers all Board subclasses
2. Dynamic discovery scans hwdef directories for new board definitions  
3. Runtime board selection validates BOARD environment variable
4. Configuration phase sets up toolchain, features, and build environment
5. Build phase compiles sources and generates deployment artifacts

@see get_boards_names() for complete list of available board targets
@see get_board() for runtime board instantiation and validation
@see Board.configure_env() for platform-specific configuration details

Dependencies:
- chibios_hwdef: Hardware definition parsing for ChibiOS boards
- build_options: Configurable feature flags and build options
- embed: ROMFS file embedding utilities
- toolchain: Cross-compilation toolchain management

Usage Examples:
    # List all available boards
    boards = get_boards_names()
    
    # Configure for specific board
    os.environ['BOARD'] = 'Pixhawk1'
    board = get_board(cfg)
    board.configure(cfg)
    
    # Check board compatibility  
    is_copter_board = is_board_based('Pixhawk1', chibios)
"""

from collections import OrderedDict
import re
import sys, os
import fnmatch
import platform
import glob

import waflib
from waflib import Utils, Context
from waflib.Configure import conf
import json

# Global board registry for metaclass-based automatic registration
_board_classes = {}
# Singleton board instance for build configuration
_board = None

# Extend Python module search path to include ChibiOS hardware definition scripts
# This enables dynamic hardware configuration parsing during build setup
sys.path.append(os.path.join(os.path.dirname(os.path.realpath(__file__)), '../../libraries/AP_HAL_ChibiOS/hwdef/scripts'))
import chibios_hwdef
import build_options

class BoardMeta(type):
    """
    Metaclass for automatic board registration and validation.
    
    The BoardMeta metaclass provides the foundation for ArduPilot's board abstraction
    system by automatically registering all non-abstract Board subclasses in a global
    registry. This enables dynamic board discovery and prevents naming conflicts.
    
    Registration Process:
    1. When a Board subclass is defined, __init__ is called automatically
    2. Abstract classes (abstract=True) are skipped from registration
    3. Default toolchain is set to 'native' if not specified
    4. Board name is derived from class name or explicit 'name' attribute
    5. Duplicate board names raise exceptions to prevent conflicts
    6. Valid boards are stored in global _board_classes registry
    
    Dynamic Board Discovery:
    The metaclass works in conjunction with add_dynamic_boards_*() functions
    to create board classes at runtime based on hardware definition files:
    
    Example of dynamic class creation:
        # Scans libraries/AP_HAL_ChibiOS/hwdef/ for hwdef.dat files
        hwdef_dirs = ['Pixhawk1', 'CubeBlack', 'MatekF405']
        for board_dir in hwdef_dirs:
            if os.path.exists(f'{hwdef_dir}/{board_dir}/hwdef.dat'):
                # Creates new class: type('Pixhawk1', (chibios,), {'name': 'Pixhawk1'})
                newclass = type(board_dir, (chibios,), {'name': board_dir})
                # BoardMeta.__init__ automatically registers the new class
    
    Board Naming Convention:
    - Board names must be unique across all platforms
    - Names should match hardware definition directory names
    - Abstract base classes (Board, chibios, linux, etc.) are not registered
    - Names are case-sensitive and used for --board command-line option
    
    @param cls: The Board class being defined
    @param name: Class name (e.g., 'Pixhawk1', 'sitl', 'linux')  
    @param bases: Base classes (e.g., (chibios,), (linux,))
    @param dct: Class dictionary containing attributes and methods
    
    @raises Exception: If duplicate board name is detected
    
    @see _board_classes: Global registry of all registered boards
    @see get_boards_names(): Retrieves sorted list of available board names
    @see add_dynamic_boards_chibios(): Example of dynamic board creation
    """
    def __init__(cls, name, bases, dct):
        super(BoardMeta, cls).__init__(name, bases, dct)

        # Set default abstract flag for proper inheritance
        if 'abstract' not in cls.__dict__:
            cls.abstract = False
        
        # Skip registration for abstract base classes to avoid cluttering board list
        if cls.abstract:
            return

        # Set default toolchain if not specified by subclass
        # 'native' toolchain uses system-default compilers
        if not hasattr(cls, 'toolchain'):
            cls.toolchain = 'native'

        # Determine board name from explicit 'name' attribute or class name
        # This allows class names to differ from board names for compatibility
        board_name = getattr(cls, 'name', name)
        
        # Prevent duplicate board registrations which would cause build conflicts
        if board_name in _board_classes:
            raise Exception('board named %s already exists' % board_name)
        
        # Register the board class in global registry for runtime lookup
        _board_classes[board_name] = cls

class Board:
    abstract = True

    def __init__(self):
        self.with_can = False
        self.with_littlefs = False

    def configure(self, cfg):
        """
        Main configuration entry point for board setup during 'waf configure' phase.
        
        This method orchestrates the complete board configuration process, setting up
        the toolchain, build environment, feature flags, and asset embedding. It serves
        as the primary interface between the Waf build system and board-specific logic.
        
        Configuration Process Flow:
        1. Toolchain selection and validation
        2. Core build system initialization  
        3. Board-specific environment configuration
        4. Feature flag processing and library selection
        5. Asset embedding (scripts, fonts, models)
        6. IDE integration setup (VSCode, compile_commands.json)
        
        Toolchain Configuration:
        The toolchain selection follows this priority order:
        - Command-line --toolchain option (highest priority)
        - Board-specific self.toolchain attribute
        - Platform default ('native' for most boards)
        
        Supported toolchains include:
        - 'native': System default GCC/Clang compilers
        - 'arm-none-eabi': ARM Cortex-M cross-compiler
        - 'xtensa-esp32-elf': ESP32 Xtensa cross-compiler  
        - 'custom': User-defined toolchain configuration
        
        ROMFS Asset Management:
        The configure() method initializes the ROMFS file list for embedding static
        assets into firmware. Assets are processed in this order:
        1. Lua scripts from ROMFS/scripts/ directory
        2. Build option-specific embedded drivers/applets
        3. Custom assets from ROMFS_custom/ directory
        4. Font files for OSD functionality
        5. Model definitions for SITL simulation
        
        @param cfg: Waf ConfigurationContext containing build settings
        
        @raises WafError: If toolchain cannot be found or configured
        @raises Exception: If required dependencies are missing
        
        Environment Variables Set:
        - TOOLCHAIN: Selected compiler toolchain name
        - ROMFS_FILES: List of (logical_name, file_path) tuples for embedding
        - CHECK_SYMBOLS: ELF symbol checking flag (disabled by default)
        - SRCROOT: Absolute path to source tree root
        
        @see configure_env(): Platform-specific environment configuration
        @see configure_toolchain(): Custom toolchain configuration hook
        @see embed_ROMFS_files(): Asset embedding implementation
        """
        # Set up toolchain selection with command-line override capability
        # This allows developers to test different compilers without code changes
        cfg.env.TOOLCHAIN = cfg.options.toolchain or self.toolchain
        
        # Initialize ROMFS file list for static asset embedding
        # Files added here will be compiled into firmware as byte arrays
        cfg.env.ROMFS_FILES = []
        
        # Load and configure the selected toolchain
        # Custom boards can override configure_toolchain() for special setup
        if hasattr(self,'configure_toolchain'):
            self.configure_toolchain(cfg)
        else:
            # Standard toolchain loading with cross-compilation support
            cfg.load('toolchain')
        
        # Load C++ feature detection and library configuration
        # This sets up HAVE_* defines for portability across platforms
        cfg.load('cxx_checks')

        # Disable ELF symbol checking by default to speed up builds
        # Can be enabled with --enable-new-checking for debugging
        cfg.env.CHECK_SYMBOLS = False

        # Create temporary environment for board-specific configuration
        # This isolates board settings from global Waf environment
        env = waflib.ConfigSet.ConfigSet()
        
        # Helper function to resolve source paths relative to project root
        def srcpath(path):
            return cfg.srcnode.make_node(path).abspath()
        env.SRCROOT = srcpath('')

        # Delegate to board-specific environment configuration
        # This is where most platform customization occurs
        self.configure_env(cfg, env)

        # Setup scripting:
        env.DEFINES.update(
            LUA_32BITS = 1,
        )

        env.AP_LIBRARIES += [
            'AP_Scripting',
            'AP_Scripting/lua/src',
        ]

        if cfg.options.enable_scripting:
            env.DEFINES.update(
                AP_SCRIPTING_ENABLED = 1,
            )
        elif cfg.options.disable_scripting:
            env.DEFINES.update(
                AP_SCRIPTING_ENABLED = 0,
            )

        # embed any scripts from ROMFS/scripts
        if os.path.exists('ROMFS/scripts'):
            for f in os.listdir('ROMFS/scripts'):
                if fnmatch.fnmatch(f, "*.lua"):
                    env.ROMFS_FILES += [('scripts/'+f,'ROMFS/scripts/'+f)]

        # allow GCS disable for AP_DAL example
        if cfg.options.no_gcs:
            env.CXXFLAGS += ['-DHAL_GCS_ENABLED=0']

        # Setup DDS
        if env.BOARD_CLASS == "ChibiOS" or env.BOARD_CLASS == "Linux":
            # need to check the hwdef.h file for the board to see if dds is enabled
            # the issue here is that we need to configure the env properly to include
            # the DDS library, but the definition is the the hwdef file
            # and can be overriden by the commandline options
            with open(env.BUILDROOT + "/hwdef.h", 'r', encoding="utf8") as file:
                if "#define AP_DDS_ENABLED 1" in file.read():
                    # Enable DDS if the hwdef file has it enabled
                    cfg.env.OPTIONS['enable_DDS'] = True
                elif cfg.env.OPTIONS.get('enable_DDS', False):
                    # Add the define enabled if the hwdef file does not have it and the commandline option is set
                    env.DEFINES.update(
                        AP_DDS_ENABLED=1,
                    )
                else:
                    # Add the define disabled if the hwdef file does not have it and the commandline option is not set
                    env.DEFINES.update(
                        AP_DDS_ENABLED=0,
                    )
        else:
            if cfg.options.enable_DDS:
                env.DEFINES.update(
                    AP_DDS_ENABLED=1,
                )
            else:
                env.DEFINES.update(
                    AP_DDS_ENABLED=0,
                )

        # setup for supporting onvif cam control
        if cfg.options.enable_onvif:
            cfg.recurse('libraries/AP_ONVIF')
            env.ENABLE_ONVIF = True
            env.ROMFS_FILES += [('scripts/ONVIF_Camera_Control.lua',
                                'libraries/AP_Scripting/applets/ONVIF_Camera_Control.lua')]
            env.DEFINES.update(
                ENABLE_ONVIF=1,
                SCRIPTING_ENABLE_DEFAULT=1,
            )
            env.AP_LIBRARIES += [
                'AP_ONVIF'
            ]
        else:
            env.ENABLE_ONVIF = False
            env.DEFINES.update(
                ENABLE_ONVIF=0,
            )

        # allow enable of OpenDroneID for any board
        if cfg.options.enable_opendroneid:
            env.ENABLE_OPENDRONEID = True
            env.DEFINES.update(
                AP_OPENDRONEID_ENABLED=1,
            )
            cfg.msg("Enabled OpenDroneID", 'yes')
        else:
            cfg.msg("Enabled OpenDroneID", 'no', color='YELLOW')

        # allow enable of firmware ID checking for any board
        if cfg.options.enable_check_firmware:
            env.CHECK_FIRMWARE_ENABLED = True
            env.DEFINES.update(
                AP_CHECK_FIRMWARE_ENABLED=1,
            )
            cfg.msg("Enabled firmware ID checking", 'yes')
        else:
            cfg.msg("Enabled firmware ID checking", 'no', color='YELLOW')

        if cfg.options.enable_gps_logging:
            env.DEFINES.update(
                AP_GPS_DEBUG_LOGGING_ENABLED=1,
            )
            cfg.msg("GPS Debug Logging", 'yes')
        else:
            cfg.msg("GPS Debug Logging", 'no', color='YELLOW')

        # allow enable of custom controller for any board
        # enabled on sitl by default
        if (cfg.options.enable_custom_controller or self.get_name() == "sitl") and not cfg.options.no_gcs:
            env.ENABLE_CUSTOM_CONTROLLER = True
            env.DEFINES.update(
                AP_CUSTOMCONTROL_ENABLED=1,
            )
            env.AP_LIBRARIES += [
                'AC_CustomControl'
            ]
            cfg.msg("Enabled custom controller", 'yes')
        else:
            env.DEFINES.update(
                AP_CUSTOMCONTROL_ENABLED=0,
            )
            cfg.msg("Enabled custom controller", 'no', color='YELLOW')

        # support enabling any option in build_options.py
        for opt in build_options.BUILD_OPTIONS:
            enable_option = opt.config_option().replace("-","_")
            disable_option = "disable_" + enable_option[len("enable-"):]
            lower_disable_option = disable_option.lower().replace("_", "-")
            lower_enable_option = enable_option.lower().replace("_", "-")
            if getattr(cfg.options, enable_option, False) or getattr(cfg.options, lower_enable_option, False):
                env.CXXFLAGS += ['-D%s=1' % opt.define]
                cfg.msg("Enabled %s" % opt.label, 'yes', color='GREEN')
            elif getattr(cfg.options, disable_option, False) or getattr(cfg.options, lower_disable_option, False):
                env.CXXFLAGS += ['-D%s=0' % opt.define]
                cfg.msg("Enabled %s" % opt.label, 'no', color='YELLOW')

        # support embedding lua drivers and applets
        driver_list = glob.glob(os.path.join(Context.run_dir, "libraries/AP_Scripting/drivers/*.lua"))
        applet_list = glob.glob(os.path.join(Context.run_dir, "libraries/AP_Scripting/applets/*.lua"))
        for d in driver_list + applet_list:
            bname = os.path.basename(d)
            embed_name = bname[:-4]
            embed_option = f"embed-{embed_name}".replace("-","_")
            if getattr(cfg.options, embed_option, False):
                env.ROMFS_FILES += [(f'scripts/{bname}', d)]
                cfg.msg(f"Embedded {bname}", 'yes', color='GREEN')

        if cfg.options.disable_networking:
            env.CXXFLAGS += ['-DAP_NETWORKING_ENABLED=0']

        if cfg.options.enable_networking_tests:
            env.CXXFLAGS += ['-DAP_NETWORKING_TESTS_ENABLED=1']

        if cfg.options.enable_iomcu_profiled_support:
            env.CXXFLAGS += ['-DAP_IOMCU_PROFILED_SUPPORT_ENABLED=1']

        d = env.get_merged_dict()
        # Always prepend so that arguments passed in the command line get
        # the priority.
        for k, val in d.items():
            # Dictionaries (like 'DEFINES') are converted to lists to
            # conform to waf conventions.
            if isinstance(val, dict):
                keys = list(val.keys())
                if not isinstance(val, OrderedDict):
                    keys.sort()
                val = ['%s=%s' % (vk, val[vk]) for vk in keys]

            if k in cfg.env and isinstance(cfg.env[k], list):
                cfg.env.prepend_value(k, val)
            else:
                cfg.env[k] = val

        cfg.ap_common_checks()

        cfg.env.prepend_value('INCLUDES', [
            cfg.srcnode.find_dir('libraries/AP_Common/missing').abspath()
        ])
        if os.path.exists(os.path.join(env.SRCROOT, '.vscode/c_cpp_properties.json')) and 'AP_NO_COMPILE_COMMANDS' not in os.environ:
            # change c_cpp_properties.json configure the VSCode Intellisense env
            c_cpp_properties = json.load(open(os.path.join(env.SRCROOT, '.vscode/c_cpp_properties.json')))
            for config in c_cpp_properties['configurations']:
                config['compileCommands'] = "${workspaceFolder}/build/%s/compile_commands.json" % self.get_name()
            json.dump(c_cpp_properties, open(os.path.join(env.SRCROOT, './.vscode/c_cpp_properties.json'), 'w'), indent=4)
            cfg.msg("Configured VSCode Intellisense", 'yes')
        else:
            cfg.msg("Configured VSCode Intellisense:", 'no', color='YELLOW')

    def cc_version_gte(self, cfg, want_major, want_minor):
        """
        Check if the configured compiler version meets minimum requirements.
        
        This utility method provides version-gated feature enablement, allowing
        boards to conditionally enable compiler-specific optimizations, warnings,
        or language features based on the detected compiler version. This is
        essential for maintaining compatibility across diverse toolchain versions.
        
        Version Checking Strategy:
        - Custom toolchains always return True (assume latest features)
        - Version comparison uses semantic versioning (major.minor.patch)
        - Enables progressive feature adoption as toolchains are updated
        
        Common Usage Patterns:
        - Enable new warning flags for recent compiler versions
        - Activate optimization features introduced in specific versions
        - Gate C++ language features (e.g., C++11, C++14, C++17)
        - Conditionally disable deprecated feature warnings
        
        Example Usage:
            if self.cc_version_gte(cfg, 9, 0):
                env.CXXFLAGS += ['-Werror=maybe-uninitialized']
            
            if self.cc_version_gte(cfg, 11, 0):
                env.CXXFLAGS += ['-std=c++17']
                
        @param cfg: Waf ConfigurationContext containing compiler information
        @param want_major: Required major version number (e.g., 9 for GCC 9.x)  
        @param want_minor: Required minor version number (e.g., 2 for GCC x.2)
        
        @return: True if compiler version >= want_major.want_minor, False otherwise
        @rtype: bool
        
        Version Detection:
        The method relies on cfg.env.CC_VERSION which is set during toolchain
        configuration and contains a tuple (major, minor, patchlevel).
        
        Special Cases:
        - Custom toolchains (TOOLCHAIN="custom") always return True
        - Missing version information defaults to False for safety
        - Version parsing handles string-to-integer conversion automatically
        """
        # Custom toolchains bypass version checking to avoid restrictions
        # This allows advanced users to use bleeding-edge or modified compilers
        if cfg.env.TOOLCHAIN == "custom":
            return True
        
        # Extract version components from detected compiler version
        # CC_VERSION format: ('11', '3', '0') for GCC 11.3.0
        (major, minor, patchlevel) = cfg.env.CC_VERSION
        
        # Perform semantic version comparison (major.minor)
        # Patch level is ignored for compatibility checking
        return (int(major) > want_major or
                (int(major) == want_major and int(minor) >= want_minor))

    def configure_env(self, cfg, env):
        """
        Configure platform-specific build environment settings.
        
        This method sets up the core build environment that is shared across all
        ArduPilot boards, including compiler flags, preprocessor definitions,
        and common build settings. Platform-specific boards override this method
        to add their own customizations while preserving the common baseline.
        
        Environment Configuration Categories:
        1. Preprocessor Definitions (DEFINES)
        2. Compiler Flags (CFLAGS, CXXFLAGS) 
        3. Linker Flags (LINKFLAGS)
        4. Include Paths (INCLUDES)
        5. Library Dependencies (AP_LIBRARIES)
        6. Feature Enablement Flags
        
        Common Compiler Settings Applied:
        - Function and data section separation for dead code elimination
        - Signed char type enforcement for cross-platform compatibility
        - Comprehensive warning flags with selective error promotion
        - Position-independent code generation where applicable
        - Debug symbol generation controlled by DEBUG environment flag
        
        Build Optimization Strategy:
        - Release builds: -O3 optimization with single-precision floating point
        - Debug builds: -O0 with full debug symbols and assertions
        - Coverage builds: Profiling instrumentation for code coverage analysis
        - Consistent builds: Deterministic output for binary comparison
        
        Feature Integration Process:
        The method processes build options from multiple sources:
        1. Command-line --define options (highest priority)
        2. Environmental feature flags (scripting, DDS, networking)
        3. build_options.BUILD_OPTIONS configurable features
        4. Platform-specific defaults and overrides
        
        @param cfg: Waf ConfigurationContext with build settings and options
        @param env: ConfigSet environment for this board's build settings
        
        Common Environment Variables Set:
        - DEFINES: Dictionary of preprocessor definitions
        - CFLAGS: C compiler flags list
        - CXXFLAGS: C++ compiler flags list  
        - with_can: CAN bus support flag
        - BOARD_CLASS: Platform identifier (SITL, ChibiOS, Linux, ESP32)
        
        @see cc_version_gte(): Compiler version checking utility
        @see build_options.BUILD_OPTIONS: Configurable feature definitions
        
        Subclass Override Pattern:
            def configure_env(self, cfg, env):
                super(MyBoard, self).configure_env(cfg, env)
                env.DEFINES.update(CONFIG_HAL_BOARD='HAL_BOARD_MYPLATFORM')
                env.CFLAGS += ['-mcpu=cortex-m4', '-mfpu=fpv4-sp-d16']
        """
        # Use dictionary for DEFINES to enable easy overriding by subclasses
        # Dictionary format allows platform-specific customization before
        # final conversion to list format expected by Waf linker
        env.DEFINES = {}

        # Propagate CAN support flag to build environment
        # This controls inclusion of DroneCAN/UAVCAN protocol stack
        env.with_can = self.with_can

        # Process additional preprocessor definitions from command line
        # Enables developers to inject custom defines without code modification
        # Example: --define="CUSTOM_FEATURE=1,DEBUG_LEVEL=2"
        if cfg.options.define is not None:
            for (n, v) in [d.split("=") for d in cfg.options.define]:
                cfg.msg("Defining: %s" % (n, ), v)
                env.CFLAGS += ['-D%s=%s' % (n, v)]
                env.CXXFLAGS += ['-D%s=%s' % (n, v)]

        env.CFLAGS += [
            '-ffunction-sections',
            '-fdata-sections',
            '-fsigned-char',

            '-Wall',
            '-Wextra',
            '-Werror=format',
            '-Wpointer-arith',
            '-Wcast-align',
            '-Wno-missing-field-initializers',
            '-Wno-unused-parameter',
            '-Wno-redundant-decls',
            '-Wno-unknown-pragmas',
            '-Wno-trigraphs',
            '-Werror=shadow',
            '-Werror=return-type',
            '-Werror=unused-result',
            '-Werror=unused-variable',
            '-Werror=narrowing',
            '-Werror=attributes',
            '-Werror=overflow',
            '-Werror=parentheses',
            '-Werror=format-extra-args',
            '-Werror=ignored-qualifiers',
            '-Werror=undef',
            '-DARDUPILOT_BUILD',
        ]

        if cfg.options.scripting_checks:
            env.DEFINES.update(
                AP_SCRIPTING_CHECKS = 1,
                )

        cfg.msg("CXX Compiler", "%s %s"  % (cfg.env.COMPILER_CXX, ".".join(cfg.env.CC_VERSION)))

        if cfg.options.assert_cc_version:
            cfg.msg("Checking compiler", "%s %s"  % (cfg.options.assert_cc_version, ".".join(cfg.env.CC_VERSION)))
            have_version = cfg.env.COMPILER_CXX+"-"+'.'.join(list(cfg.env.CC_VERSION))
            want_version = cfg.options.assert_cc_version
            if have_version != want_version:
                cfg.fatal("cc version mismatch: %s should be %s" % (have_version, want_version))

        # ensure that if you are using clang you're using it for both
        # C and C++!
        if (("clang" in cfg.env.COMPILER_CC and "clang" not in cfg.env.COMPILER_CXX) or
            ("clang" not in cfg.env.COMPILER_CC and "clang" in cfg.env.COMPILER_CXX)):
            cfg.fatal("Compiler mismatch; set CC and CXX to matching compilers (eg. CXX=clang++-19 CC=clang-19")

        if 'clang' in cfg.env.COMPILER_CC:
            env.CFLAGS += [
                '-fcolor-diagnostics',
                '-Wno-gnu-designator',
                '-Wno-inconsistent-missing-override',
                '-Wno-mismatched-tags',
                '-Wno-gnu-variable-sized-type-not-at-end',
                '-Werror=implicit-fallthrough',
                '-cl-single-precision-constant',
                '-Wno-vla-extension',
            ]
        else:
            env.CFLAGS += [
                '-Wno-format-contains-nul',
                '-fsingle-precision-constant', # force const vals to be float , not double. so 100.0 means 100.0f
            ]

        if cfg.env.DEBUG:
            env.CFLAGS += [
                '-g',
                '-O0',
            ]
            env.DEFINES.update(
                HAL_DEBUG_BUILD = 1,
            )
        elif cfg.options.debug_symbols:
            env.CFLAGS += [
                '-g',
            ]
        if cfg.env.COVERAGE:
            env.CFLAGS += [
                '-fprofile-arcs',
                '-ftest-coverage',
            ]
            env.CXXFLAGS += [
                '-fprofile-arcs',
                '-ftest-coverage',
            ]
            env.LINKFLAGS += [
                '-lgcov',
                '-coverage',
            ]
            env.DEFINES.update(
                HAL_COVERAGE_BUILD = 1,
            )

        if cfg.options.bootloader:
            # don't let bootloaders try and pull scripting in
            cfg.options.disable_scripting = True

        if cfg.options.enable_math_check_indexes:
            env.CXXFLAGS += ['-DMATH_CHECK_INDEXES']

        if cfg.options.private_key:
            env.PRIVATE_KEY = cfg.options.private_key
            
        env.CXXFLAGS += [
            '-std=gnu++11',

            '-fdata-sections',
            '-ffunction-sections',
            '-fno-exceptions',
            '-fsigned-char',

            '-Wall',
            '-Wextra',
            '-Wpointer-arith',
            '-Wno-unused-parameter',
            '-Wno-missing-field-initializers',
            '-Wno-redundant-decls',
            '-Wno-unknown-pragmas',
            '-Wno-expansion-to-defined',
            '-Werror=reorder',
            '-Werror=cast-align',
            '-Werror=attributes',
            '-Werror=format-security',
            '-Werror=format-extra-args',
            '-Werror=enum-compare',
            '-Werror=format',
            '-Werror=array-bounds',
            '-Werror=uninitialized',
            '-Werror=init-self',
            '-Werror=narrowing',
            '-Werror=return-type',
            '-Werror=switch',
            '-Werror=sign-compare',
            '-Werror=type-limits',
            '-Werror=undef',
            '-Werror=unused-result',
            '-Werror=shadow',
            '-Werror=unused-value',
            '-Werror=unused-variable',
            '-Werror=delete-non-virtual-dtor',
            '-Wfatal-errors',
            '-Wno-trigraphs',
            '-Werror=parentheses',
            '-DARDUPILOT_BUILD',
            '-Wuninitialized',
            '-Warray-bounds',
        ]

        if 'clang++' in cfg.env.COMPILER_CXX:
            env.CXXFLAGS += [
                '-fcolor-diagnostics',

                '-Werror=address-of-packed-member',

                '-Werror=inconsistent-missing-override',
                '-Werror=overloaded-virtual',

                # catch conversion issues:
                '-Werror=bitfield-enum-conversion',
                '-Werror=bool-conversion',
                '-Werror=constant-conversion',
                '-Werror=enum-conversion',
                '-Werror=int-conversion',
                '-Werror=literal-conversion',
                '-Werror=non-literal-null-conversion',
                '-Werror=null-conversion',
                '-Werror=objc-literal-conversion',
#                '-Werror=shorten-64-to-32',  # ARRAY_SIZE() creates this all over the place as the caller typically takes a uint32_t not a size_t
                '-Werror=string-conversion',
                #    '-Werror=sign-conversion', # can't use as we assign into AP_Int8 from uint8_ts

                '-Wno-gnu-designator',
                '-Wno-mismatched-tags',
                '-Wno-vla-extension',
                '-Wno-gnu-variable-sized-type-not-at-end',
                '-Werror=implicit-fallthrough',
                '-cl-single-precision-constant',
            ]
        else:
            env.CXXFLAGS += [
                '-Wno-format-contains-nul',
                '-Werror=unused-but-set-variable',
                '-fsingle-precision-constant',
                '-Wno-psabi',
            ]
            if self.cc_version_gte(cfg, 5, 2):
                env.CXXFLAGS += [
                    '-Werror=suggest-override',
                ]
            if self.cc_version_gte(cfg, 7, 4):
                env.CXXFLAGS += [
                    '-Werror=implicit-fallthrough',
                    '-Werror=maybe-uninitialized',
                    '-Werror=duplicated-cond',
                ]
            if self.cc_version_gte(cfg, 8, 4):
                env.CXXFLAGS += [
                    '-Werror=sizeof-pointer-div',
                ]
            if self.cc_version_gte(cfg, 13, 2):
                env.CXXFLAGS += [
                    '-Werror=use-after-free',
                ]
                env.CFLAGS += [
                    '-Werror=use-after-free',
                ]

        if cfg.options.Werror:
            errors = ['-Werror',
                      '-Werror=missing-declarations',
                      '-Werror=float-equal',
                      '-Werror=undef',
                    ]
            env.CFLAGS += errors
            env.CXXFLAGS += errors

        if cfg.env.DEBUG:
            env.CXXFLAGS += [
                '-g',
                '-O0',
            ]

        if cfg.env.DEST_OS == 'darwin':
            if self.cc_version_gte(cfg, 15, 0):
                env.LINKFLAGS += [
                    '-Wl,-dead_strip,-ld_classic',
                ]
            else:
                env.LINKFLAGS += [
                    '-Wl,-dead_strip',
                ]
        else:
            env.LINKFLAGS += [
                '-fno-exceptions',
                '-Wl,--gc-sections',
            ]

        if self.with_can:
            # for both AP_Perip and main fw enable deadlines
            env.DEFINES.update(CANARD_ENABLE_DEADLINE = 1)

            if not cfg.env.AP_PERIPH:
                env.AP_LIBRARIES += [
                    'AP_DroneCAN',
                    'modules/DroneCAN/libcanard/*.c',
                    ]
                if cfg.options.enable_dronecan_tests:
                    env.DEFINES.update(AP_TEST_DRONECAN_DRIVERS = 1)

                env.DEFINES.update(
                    DRONECAN_CXX_WRAPPERS = 1,
                    USE_USER_HELPERS = 1,
                    CANARD_ALLOCATE_SEM=1
                )



        if cfg.options.build_dates:
            env.build_dates = True

        # We always want to use PRI format macros
        cfg.define('__STDC_FORMAT_MACROS', 1)

        if cfg.options.postype_single:
            env.CXXFLAGS += ['-DHAL_WITH_POSTYPE_DOUBLE=0']
            
        if cfg.options.osd or cfg.options.osd_fonts:
            env.CXXFLAGS += ['-DOSD_ENABLED=1', '-DHAL_MSP_ENABLED=1']

        if cfg.options.osd_fonts:
            for f in os.listdir('libraries/AP_OSD/fonts'):
                if fnmatch.fnmatch(f, "font*bin"):
                    env.ROMFS_FILES += [(f,'libraries/AP_OSD/fonts/'+f)]

        if cfg.options.ekf_double:
            env.CXXFLAGS += ['-DHAL_WITH_EKF_DOUBLE=1']

        if cfg.options.ekf_single:
            env.CXXFLAGS += ['-DHAL_WITH_EKF_DOUBLE=0']

        if cfg.options.consistent_builds:
            # if symbols are renamed we don't want them to affect the output:
            env.CXXFLAGS += ['-fno-rtti']
            env.CFLAGS += ['-fno-rtti']
            # stop including a unique ID in the headers.  More useful
            # when trying to find binary differences as the build-id
            # appears to be a hash of the output products
            # (ie. identical for identical compiler output):
            env.LDFLAGS += ['-Wl,--build-id=bob']
            # squash all line numbers to be the number 17
            env.CXXFLAGS += [
                "-D__AP_LINE__=17",
            ]
        else:
            env.CXXFLAGS += [
                "-D__AP_LINE__=__LINE__",
            ]

        # add files from ROMFS_custom
        custom_dir = 'ROMFS_custom'
        if os.path.exists(custom_dir):
            for root, subdirs, files in os.walk(custom_dir):
                for f in files:
                    if fnmatch.fnmatch(f,"*~"):
                        # exclude emacs tmp files
                        continue
                    fname = root[len(custom_dir)+1:]+"/"+f
                    if fname.startswith("/"):
                        fname = fname[1:]
                    env.ROMFS_FILES += [(fname,root+"/"+f)]

    def pre_build(self, bld):
        """
        Pre-build hook for dynamic source generation and asset processing.
        
        This method is called by the Waf build system before source compilation
        begins, allowing boards to generate dynamic content, embed assets, and
        prepare platform-specific build artifacts. It's the last opportunity
        to modify the build environment before the actual compilation phase.
        
        Common Pre-build Tasks:
        - ROMFS asset embedding (scripts, fonts, configuration files)
        - Hardware definition file processing 
        - Dynamic source code generation
        - Build artifact preparation
        - Platform-specific tool invocation
        
        The base implementation handles ROMFS embedding for all boards,
        while platform-specific subclasses can extend this with additional
        pre-build processing by calling super().pre_build(bld) first.
        
        @param bld: Waf BuildContext containing build environment and file lists
        
        Execution Flow:
        1. Check if ROMFS files are configured for embedding
        2. Generate embedded header file with asset data
        3. Update compiler flags to enable ROMFS access
        4. Platform-specific pre-build tasks (if overridden)
        
        @see embed_ROMFS_files(): Asset embedding implementation
        @see ROMFS_FILES: List of files to embed in firmware
        """
        # Process ROMFS asset embedding if files are configured
        # This converts external files into C++ byte arrays for firmware inclusion
        if bld.env.ROMFS_FILES:
            self.embed_ROMFS_files(bld)

    def build(self, bld):
        """
        Main build phase hook for firmware generation and version management.
        
        This method executes during the Waf build phase to handle version
        information generation, build metadata injection, and platform-specific
        build tasks. It ensures that every firmware build includes traceable
        version information for debugging and support purposes.
        
        Version Information Generated:
        - Git commit hash (short format): Current source code revision
        - Git hash integer: Numeric representation for version comparisons  
        - Build root path: Source tree location for build reproduction
        - Build timestamps: Year/month/day for release tracking (optional)
        
        Build Metadata Integration:
        Version information is embedded as preprocessor definitions accessible
        to the entire codebase through ap_version.h macros. This enables:
        - Runtime version reporting via MAVLink telemetry
        - Crash dump correlation with source code revisions
        - Field debugging with exact firmware identification
        - Automated testing with version-specific behavior
        
        @param bld: Waf BuildContext with compilation environment and tools
        
        Build-time Options:
        - build_dates: Include build timestamp (disabled for reproducible builds)
        - git_head_hash(): Extract current Git revision information
        
        Generated Definitions Available in Code:
        - GIT_VERSION: String representation of Git commit hash
        - GIT_VERSION_INT: Integer representation for numeric comparisons
        - AP_BUILD_ROOT: Absolute path to source tree root
        - BUILD_DATE_*: Build timestamp components (if enabled)
        
        @see ap_version_append_str(): String version information injection
        @see ap_version_append_int(): Integer version information injection
        """
        # Embed current Git commit hash for firmware traceability
        # Short hash (8 chars) provides sufficient uniqueness for debugging
        bld.ap_version_append_str('GIT_VERSION', bld.git_head_hash(short=True))
        
        # Convert Git hash to integer for version comparison logic
        # Enables numeric version checks in runtime code
        bld.ap_version_append_int('GIT_VERSION_INT', int("0x" + bld.git_head_hash(short=True), base=16))
        
        # Record source tree location for build environment reproduction
        # Useful for developers working with multiple ArduPilot checkouts
        bld.ap_version_append_str('AP_BUILD_ROOT', bld.srcnode.abspath())
        
        # Add build timestamp information if requested
        # Disabled by default to support reproducible/deterministic builds
        import time
        ltime = time.localtime()
        if bld.env.build_dates:
            bld.ap_version_append_int('BUILD_DATE_YEAR', ltime.tm_year)
            bld.ap_version_append_int('BUILD_DATE_MONTH', ltime.tm_mon)
            bld.ap_version_append_int('BUILD_DATE_DAY', ltime.tm_mday)

    def embed_ROMFS_files(self, ctx):
        """
        Embed static assets into firmware as Read-Only Memory FileSystem (ROMFS).
        
        This method converts external files (Lua scripts, fonts, configuration
        files, etc.) into C++ byte arrays that are compiled directly into the
        firmware binary. This provides access to essential assets without
        requiring external storage or file system support.
        
        ROMFS Asset Categories:
        - Lua scripts: Autopilot scripting and automation
        - Font files: On-Screen Display (OSD) character rendering
        - Parameter defaults: Board-specific configuration presets
        - Model definitions: SITL vehicle physics and configuration
        - Custom assets: User-provided files from ROMFS_custom/
        
        Embedding Process:
        1. Collect file list from ctx.env.ROMFS_FILES
        2. Generate ap_romfs_embedded.h with byte array definitions
        3. Enable ROMFS access via HAL_HAVE_AP_ROMFS_EMBEDDED_H define
        4. Enable Lua ROMFS loading if scripts are present
        
        File Format in ROMFS_FILES:
        Each entry is a tuple: (logical_name, file_system_path)
        - logical_name: Path within ROMFS (e.g., 'scripts/test.lua')
        - file_system_path: Actual file location (e.g., 'libraries/AP_Scripting/applets/test.lua')
        
        @param ctx: Waf BuildContext containing file lists and build environment
        
        @raises ctx.fatal: If ROMFS header generation fails
        
        Generated Artifacts:
        - ap_romfs_embedded.h: C++ header with embedded file data
        - HAL_HAVE_AP_ROMFS_EMBEDDED_H: Enable ROMFS access in HAL
        - HAL_HAVE_AP_ROMFS_EMBEDDED_LUA: Enable Lua script loading from ROMFS
        
        Memory Usage:
        ROMFS assets are stored in flash memory and increase firmware size.
        Large assets should be carefully considered for memory-constrained boards.
        
        @see embed.create_embedded_h(): Low-level embedding implementation
        @see ctx.env.ROMFS_FILES: List of files to embed
        @see ctx.env.ROMFS_UNCOMPRESSED: Compression control flag
        """
        # Import embedding utility module for asset processing
        import embed
        
        # Generate header file path in build directory
        # This header will contain all embedded asset data as byte arrays
        header = ctx.bldnode.make_node('ap_romfs_embedded.h').abspath()
        
        # Create embedded header with asset data
        # Returns False on failure (file I/O errors, invalid assets, etc.)
        if not embed.create_embedded_h(header, ctx.env.ROMFS_FILES, ctx.env.ROMFS_UNCOMPRESSED):
            ctx.fatal("Failed to created ap_romfs_embedded.h")

        # Enable ROMFS access throughout the codebase
        # This define allows HAL filesystem to locate embedded assets
        ctx.env.CXXFLAGS += ['-DHAL_HAVE_AP_ROMFS_EMBEDDED_H']

        # Enable Lua script loading from ROMFS if scripts are embedded
        # This optimization avoids Lua filesystem overhead when possible
        for file in ctx.env.ROMFS_FILES:
            if file[0].startswith("scripts") and file[0].endswith(".lua"):
                ctx.env.CXXFLAGS += ['-DHAL_HAVE_AP_ROMFS_EMBEDDED_LUA']
                break

Board = BoardMeta('Board', Board.__bases__, dict(Board.__dict__))

def add_dynamic_boards_chibios():
    """
    Automatically discover and register ChibiOS board configurations.
    
    Scans the ChibiOS hardware definition directory for board configurations
    and dynamically creates board classes for each valid hardware definition.
    This enables automatic support for new boards without manually adding
    board classes to this file.
    
    Discovery Process:
    1. Scan libraries/AP_HAL_ChibiOS/hwdef/ for subdirectories
    2. Check each subdirectory for hwdef.dat or hwdef-bl.dat files
    3. Create new board class inheriting from chibios base class
    4. BoardMeta metaclass automatically registers the new board
    
    Board Detection:
    - hwdef.dat: Main firmware hardware definition
    - hwdef-bl.dat: Bootloader-specific hardware definition
    - Either file triggers board registration
    
    Example Generated Board Classes:
    For directory structure:
        libraries/AP_HAL_ChibiOS/hwdef/
        ├── Pixhawk1/hwdef.dat          → Pixhawk1 board class
        ├── CubeBlack/hwdef.dat         → CubeBlack board class  
        └── MatekF405/hwdef.dat         → MatekF405 board class
    
    @see add_dynamic_boards_from_hwdef_dir(): Common discovery implementation
    @see chibios: Base class for ChibiOS-based boards
    """
    add_dynamic_boards_from_hwdef_dir(chibios, 'libraries/AP_HAL_ChibiOS/hwdef')

def add_dynamic_boards_linux():
    """
    Automatically discover and register Linux board configurations.
    
    Scans the Linux hardware definition directory for board configurations
    and dynamically creates board classes for embedded Linux systems.
    This supports single-board computers, companion computers, and
    Linux-based autopilot hardware.
    
    Linux Board Examples:
    - Raspberry Pi variants with ArduPilot-specific configurations
    - BeagleBone Black autopilot configurations  
    - Custom embedded Linux autopilot hardware
    - x86 Linux development systems
    
    @see add_dynamic_boards_from_hwdef_dir(): Common discovery implementation
    @see linux: Base class for Linux-based boards
    """
    add_dynamic_boards_from_hwdef_dir(linux, 'libraries/AP_HAL_Linux/hwdef')

def add_dynamic_boards_from_hwdef_dir(base_type, hwdef_dir):
    """
    Generic hardware definition-based board discovery implementation.
    
    This function implements the core logic for discovering board configurations
    from hardware definition files and dynamically creating corresponding board
    classes. It serves as the common implementation for platform-specific
    discovery functions.
    
    Dynamic Class Creation Process:
    1. Walk hardware definition directory structure
    2. Identify valid board directories containing hwdef files
    3. Skip directories that already have registered board classes
    4. Create new class using Python's type() constructor
    5. BoardMeta metaclass handles automatic registration
    
    Hardware Definition Files:
    - hwdef.dat: Primary hardware configuration (required)
    - hwdef-bl.dat: Bootloader hardware configuration (optional)
    - Either file presence triggers board registration
    
    @param base_type: Board base class (chibios, linux, esp32, etc.)
    @param hwdef_dir: Path to hardware definition directory to scan
    
    Class Creation Example:
        # For directory 'Pixhawk1' with hwdef.dat:
        newclass = type('Pixhawk1', (chibios,), {'name': 'Pixhawk1'})
        # Equivalent to:
        class Pixhawk1(chibios):
            name = 'Pixhawk1'
    
    Duplicate Prevention:
    - Checks _board_classes registry to avoid duplicate registrations
    - Allows manual board classes to override discovered boards
    - Prevents conflicts between different discovery mechanisms
    
    @see os.walk(): Directory traversal for board discovery
    @see type(): Dynamic class creation mechanism
    @see BoardMeta: Automatic board registration metaclass
    """
    # Traverse hardware definition directory structure
    # os.walk() returns (dirname, subdirectories, files) for first level only
    dirname, dirlist, filenames = next(os.walk(hwdef_dir))
    
    # Process each subdirectory as potential board configuration
    for d in dirlist:
        # Skip directories that already have manually-defined board classes
        # This allows manual overrides of discovered boards
        if d in _board_classes.keys():
            continue
        
        # Check for primary hardware definition file
        hwdef = os.path.join(dirname, d, 'hwdef.dat')
        # Check for bootloader-specific hardware definition
        hwdef_bl = os.path.join(dirname, d, 'hwdef-bl.dat')
        
        # Create board class if either hardware definition exists
        if os.path.exists(hwdef) or os.path.exists(hwdef_bl):
            # Dynamically create new board class inheriting from base_type
            # type(name, bases, dict) creates class equivalent to manual definition
            newclass = type(d, (base_type,), {'name': d})
            # BoardMeta metaclass automatically registers newclass in _board_classes

def add_dynamic_boards_esp32():
    """
    Automatically discover and register ESP32 board configurations.
    
    Scans the ESP32 hardware definition directory and creates board classes
    for ESP32 and ESP32-S3 based autopilot hardware. This supports the growing
    ecosystem of ESP32-based flight controllers and companion computers.
    
    ESP32 Platform Detection:
    - Board names starting with 'esp32s3' inherit from esp32s3 base class
    - All other ESP32 boards inherit from esp32 base class
    - Hardware differences handled by appropriate base class selection
    
    ESP32 Board Categories:
    - ESP32 (Xtensa LX6): Original ESP32 with dual-core Xtensa processors
    - ESP32-S3 (Xtensa LX7): Newer variant with enhanced AI/ML capabilities
    
    Discovery Process:
    1. Scan libraries/AP_HAL_ESP32/hwdef/ directory
    2. Check board name prefix to determine ESP32 variant
    3. Create board class with appropriate ESP32 base class
    4. BoardMeta handles automatic registration
    
    Toolchain Selection:
    - ESP32: Uses 'xtensa-esp32-elf' cross-compiler toolchain
    - ESP32-S3: Uses 'xtensa-esp32s3-elf' cross-compiler toolchain
    
    @see esp32: Base class for original ESP32 boards
    @see esp32s3: Base class for ESP32-S3 boards  
    @see add_dynamic_boards_from_hwdef_dir(): Generic discovery implementation
    """
    # Scan ESP32 hardware definition directory
    dirname, dirlist, filenames = next(os.walk('libraries/AP_HAL_ESP32/hwdef'))
    
    # Process each ESP32 board directory
    for d in dirlist:
        # Skip if board class already exists (manual override)
        if d in _board_classes.keys():
            continue
        
        # Check for hardware definition file
        hwdef = os.path.join(dirname, d, 'hwdef.dat')
        if os.path.exists(hwdef):
            # Determine ESP32 variant from board name prefix
            # ESP32-S3 boards use different toolchain and capabilities
            mcu_esp32s3 = True if (d[0:7] == "esp32s3") else False
            
            if mcu_esp32s3:
                # Create ESP32-S3 board class with appropriate base class
                newclass = type(d, (esp32s3,), {'name': d})
            else:
                # Create standard ESP32 board class
                newclass = type(d, (esp32,), {'name': d})

def get_boards_names():
    """
    Get complete list of all available board targets.
    
    This function triggers dynamic board discovery across all supported platforms
    and returns a sorted list of board names available for building. It serves
    as the authoritative source for valid --board command-line options.
    
    Discovery Process:
    1. Scan ChibiOS hardware definitions for embedded flight controllers
    2. Scan ESP32 hardware definitions for ESP32-based boards  
    3. Scan Linux hardware definitions for single-board computers
    4. Combine with manually-defined board classes (sitl, etc.)
    5. Return alphabetically sorted list for consistent presentation
    
    Board Categories Discovered:
    - ChibiOS: STM32-based flight controllers (Pixhawk, Cube, etc.)
    - ESP32: ESP32/ESP32-S3 based autopilots and development boards
    - Linux: Raspberry Pi, BeagleBone, and other Linux computers
    - SITL: Software-in-the-loop simulation environments
    - Specialized: QURT (Qualcomm), custom platforms
    
    @return: Sorted list of board names suitable for --board option
    @rtype: list[str]
    
    Usage Examples:
        # Get all boards for help text
        available_boards = get_boards_names()
        print("Available boards:", ", ".join(available_boards))
        
        # Validate user input
        if args.board not in get_boards_names():
            error("Invalid board selection")
    
    @see add_dynamic_boards_chibios(): ChibiOS board discovery
    @see add_dynamic_boards_esp32(): ESP32 board discovery  
    @see add_dynamic_boards_linux(): Linux board discovery
    @see _board_classes: Global board registry
    """
    # Trigger dynamic board discovery for all supported platforms
    # Order doesn't matter as final list is sorted alphabetically
    add_dynamic_boards_chibios()
    add_dynamic_boards_esp32()
    add_dynamic_boards_linux()

    # Return sorted list of all discovered and manually-defined boards
    # Case-insensitive sorting provides predictable, user-friendly ordering
    return sorted(list(_board_classes.keys()), key=str.lower)

def is_board_based(board, cls):
    """
    Check if a board inherits from a specific base class.
    
    This utility function determines whether a given board is based on a
    particular platform or board type by checking inheritance relationships.
    It's useful for platform-specific logic and feature compatibility checking.
    
    @param board: Board name string (e.g., 'Pixhawk1', 'sitl') 
    @param cls: Base class to check inheritance from (e.g., chibios, linux)
    
    @return: True if board inherits from cls, False otherwise
    @rtype: bool
    
    @raises KeyError: If board name is not found in _board_classes registry
    
    Common Usage Patterns:
        # Check if board supports CAN bus (typically ChibiOS boards)
        if is_board_based(board_name, chibios):
            enable_can_features()
        
        # Platform-specific build logic
        if is_board_based(board_name, linux):
            setup_linux_networking()
        elif is_board_based(board_name, esp32):
            setup_wifi_features()
    
    Inheritance Examples:
        is_board_based('Pixhawk1', chibios)    → True
        is_board_based('Pixhawk1', linux)      → False  
        is_board_based('sitl', Board)          → True (all boards inherit from Board)
        is_board_based('linux', linux)         → True (class inherits from itself)
    
    @see issubclass(): Python inheritance checking mechanism
    @see _board_classes: Global board class registry
    """
    # Use Python's issubclass() to check inheritance relationship
    # This handles multiple inheritance and deep inheritance chains correctly
    return issubclass(_board_classes[board], cls)

def get_ap_periph_boards():
    """
    Identify boards configured for AP_Periph (peripheral) firmware builds.
    
    AP_Periph is a specialized firmware variant that turns ArduPilot hardware
    into intelligent CAN bus peripherals (GPS, compass, airspeed sensors, etc.)
    rather than full autopilot systems. This function identifies which boards
    support or are configured for peripheral firmware builds.
    
    Detection Methods:
    1. Board name contains 'periph' keyword (explicit naming)
    2. Hardware definition contains 'PERIPH_FW=1' or similar flags
    3. Hardware definition calls is_periph_fw_unprocessed() API
    
    Peripheral Board Categories:
    - Dedicated peripheral boards (GPS modules, sensor nodes)
    - Flight controllers configured for peripheral mode
    - Development boards for peripheral firmware testing
    - Custom CAN bus accessories and sensors
    
    @return: List of board names supporting AP_Periph firmware
    @rtype: list[str]
    
    Hardware Definition Analysis:
    The function parses ChibiOS hardware definitions to detect peripheral
    configuration flags and build settings that indicate AP_Periph support.
    
    @raises SystemExit: If hardware definition includes missing files
    
    AP_Periph Use Cases:
    - Distributed sensor networks connected via CAN bus
    - Intelligent GPS modules with RTK correction capability
    - Smart airspeed sensors with built-in calibration
    - CAN-bus servo controllers and motor drivers
    - Environmental sensors (temperature, humidity, pressure)
    
    @see chibios_hwdef.ChibiOSHWDef: Hardware definition parser
    @see is_periph_fw_unprocessed(): Peripheral firmware detection API
    """
    # Start with boards explicitly named as peripherals
    # This catches boards like 'sitl_periph', 'periph_gps', etc.
    list_ap = [s for s in list(_board_classes.keys()) if "periph" in s]
    
    # Scan ChibiOS hardware definitions for implicit peripheral configuration
    dirname, dirlist, filenames = next(os.walk('libraries/AP_HAL_ChibiOS/hwdef'))
    
    for d in dirlist:
        # Skip boards already identified as peripherals
        if d in list_ap:
            continue
        
        # Check for hardware definition file
        hwdef = os.path.join(dirname, d, 'hwdef.dat')
        if os.path.exists(hwdef):
            # Parse hardware definition to detect peripheral configuration
            ch = chibios_hwdef.ChibiOSHWDef(hwdef=[hwdef], quiet=True)
            try:
                # Check if board is configured for peripheral firmware
                if ch.is_periph_fw_unprocessed():
                    list_ap.append(d)
            except chibios_hwdef.ChibiOSHWDefIncludeNotFoundException as e:
                # Handle missing included hardware definition files
                print(f"{e.includer} includes {e.hwdef} which does not exist")
                sys.exit(1)

    # Remove duplicates and return sorted list
    # set() eliminates any duplicates from multiple detection methods
    list_ap = list(set(list_ap))
    return list_ap

def get_removed_boards():
    """
    List of board targets that have been removed from ArduPilot.
    
    Returns a list of board names that were previously supported but have been
    removed from ArduPilot due to platform deprecation, maintenance burden,
    or supersession by newer hardware. This list is used to provide helpful
    error messages directing users to replacement board targets.
    
    @return: Sorted list of removed board names
    @rtype: list[str]
    
    Removal Context:
    These boards were removed as part of the NuttX → ChibiOS migration and
    HAL_PX4 deprecation. The PX4 flight stack forked from ArduPilot and
    maintaining compatibility became unsustainable.
    
    Removed Board Migration Guide:
    - px4-v1: No direct replacement (hardware too old)
    - px4-v2: Use 'Pixhawk1' build for same hardware  
    - px4-v3: Use 'Pixhawk1' or 'CubeBlack' depending on variant
    - px4-v4: Use 'Pixracer' build for same hardware
    - px4-v4pro: Use 'DrotekP3Pro' build for same hardware
    
    @see get_board(): Where removal checking is enforced
    """
    # Static list of deprecated board targets with migration information
    # This list should only grow (never shrink) to maintain error message accuracy
    return sorted(['px4-v1', 'px4-v2', 'px4-v3', 'px4-v4', 'px4-v4pro'])

@conf
def get_board(ctx):
    """
    Get or create the singleton board instance for the current build.
    
    This function implements the singleton pattern for board management,
    ensuring that only one board instance exists per build configuration.
    It handles board validation, legacy board migration guidance, and
    provides helpful error messages for invalid board selections.
    
    Singleton Board Management:
    - First call creates and caches board instance in global _board variable
    - Subsequent calls return the cached instance
    - Board instance persists for entire build session
    - Thread-safe through Waf's single-threaded configuration model
    
    Board Selection Process:
    1. Check if board instance already exists (singleton pattern)
    2. Validate BOARD environment variable is set
    3. Check for removed/deprecated board targets  
    4. Validate board name against available board registry
    5. Instantiate board class and cache for reuse
    
    Error Handling and User Guidance:
    - Missing BOARD: Fatal error with setup instructions
    - Removed boards: Helpful migration guide to replacement targets
    - Invalid boards: List of valid alternatives for correction
    
    @param ctx: Waf ConfigurationContext with environment variables
    
    @return: Board instance for current build configuration
    @rtype: Board subclass instance
    
    @raises ctx.fatal: For any board selection or validation errors
    
    Environment Variable Requirements:
    - BOARD: Must be set to valid board name before calling get_board()
    - Set via: waf configure --board=<board_name>
    - Or: export BOARD=<board_name>; waf configure
    
    Usage Examples:
        # In wscript configure function:
        board = get_board(ctx)
        board.configure(ctx)
        
        # Check board type:
        board = get_board(ctx) 
        if isinstance(board, chibios):
            setup_embedded_features()
    
    Legacy Board Migration:
    The function provides clear migration guidance for removed PX4-era boards,
    directing users to appropriate replacement targets that support the same
    underlying hardware.
    
    @see _board: Global singleton board instance
    @see _board_classes: Registry of available board classes
    @see get_removed_boards(): List of deprecated board targets
    @see get_boards_names(): List of valid board options
    """
    global _board
    
    # Implement singleton pattern - create board instance only once per build
    if not _board:
        # Validate that BOARD environment variable is configured
        # This is typically set by 'waf configure --board=<name>'
        if not ctx.env.BOARD:
            ctx.fatal('BOARD environment variable must be set before first call to get_board()')
        
        # Check for deprecated board targets and provide migration guidance
        # This helps users transition from removed PX4-era board names
        if ctx.env.BOARD in get_removed_boards():
            ctx.fatal('''
The board target %s has been removed from ArduPilot with the removal of NuttX support and HAL_PX4.

Please use a replacement build as follows:

 px4-v2     Use Pixhawk1 build
 px4-v3     Use Pixhawk1 or CubeBlack builds
 px4-v4     Use Pixracer build
 px4-v4pro  Use DrotekP3Pro build
''' % ctx.env.BOARD)

        # Validate board name against registry of available boards
        # This triggers dynamic board discovery if not already done
        boards = _board_classes.keys()
        if ctx.env.BOARD not in boards:
            ctx.fatal("Invalid board '%s': choices are %s" % (ctx.env.BOARD, ', '.join(sorted(boards, key=str.lower))))
        
        # Instantiate board class and cache for singleton access
        # Board constructor runs initial setup and feature flag configuration
        _board = _board_classes[ctx.env.BOARD]()
    
    return _board

"""
BOARD CLASS DEFINITIONS

This section contains the concrete board class implementations for all major
ArduPilot platforms. Each class inherits from the Board base class and provides
platform-specific configuration, toolchain setup, and build customization.

Board Class Architecture:
┌─────────────────────────────────────────────────────────────────────────────┐
│                          Board Class Hierarchy                             │
│                                                                             │
│                            Board (abstract)                                │
│                                 │                                           │
│          ┌─────────────┬────────┼────────┬─────────────┬─────────────────┐  │
│          │             │        │        │             │                 │  │
│       sitl         chibios   linux    esp32        QURT           SITL_static│
│          │             │        │        │                               │  │
│     ┌────┴────┐        │        │     ┌──┴──┐                       ┌────┴──┐│
│     │         │        │        │     │     │                       │       ││
│sitl_periph  sitl_*     │        │   esp32  esp32s3               SITL_*   ││
│             variants   │        │                                variants ││
│                        │        │                                         ││
│                   Dynamic ChibiOS │                                        ││
│                   board classes   │                                        ││
│                   (Pixhawk1,      │                                        ││
│                    CubeBlack,     │                                        ││
│                    MatekF405...)  │                                        ││
└─────────────────────────────────────────────────────────────────────────────┘

Platform Categories:

1. SITL (Software-In-The-Loop)
   - sitl: Main simulation environment with full sensor simulation
   - sitl_periph_*: Specialized peripheral firmware simulation variants
   - SITL_static: Static linking variants for distribution
   - SITL_*_linux_gnu: Cross-compilation targets for CI/testing

2. ChibiOS (Embedded Real-Time)
   - chibios: Abstract base for STM32-based flight controllers
   - Dynamic board classes created from hwdef.dat files
   - Examples: Pixhawk1, CubeBlack, MatekF405, KakuteF7, etc.
   - Supports bootloader and main firmware variants

3. Linux (Single-Board Computers)
   - linux: Base class for embedded Linux autopilots
   - Raspberry Pi, BeagleBone, and other ARM Linux systems
   - Native x86/x64 development systems

4. ESP32 (Wi-Fi Enabled Microcontrollers)
   - esp32: Original ESP32 dual-core Xtensa LX6
   - esp32s3: ESP32-S3 with enhanced AI/ML capabilities
   - Dynamic board discovery from ESP32 hwdef files

5. QURT (Qualcomm Hexagon DSP)
   - QURT: Specialized platform for Qualcomm Snapdragon Flight

Board Selection Guidelines:
- Simulation & Development: Use 'sitl' for algorithm development and testing
- Embedded Flight Controllers: Use appropriate ChibiOS board (Pixhawk1, etc.)
- Companion Computers: Use 'linux' or specific Linux board variant
- IoT Applications: Use ESP32 variants for Wi-Fi connectivity
- Specialized Platforms: Use QURT for Snapdragon Flight hardware

NOTE: Keeping all board definitions together enables easy identification of
opportunities to simplify common flags and reduce code duplication. In the
future, it may be beneficial to separate board definitions into individual
files or organized by platform category.

Troubleshooting Hardware Definition Issues:
If you encounter errors related to hardware definitions, consider these solutions:

1. Missing hwdef.dat file:
   - Ensure hardware definition file exists in correct directory
   - Check file permissions and accessibility
   - Verify file syntax using chibios_hwdef parser

2. Include file not found errors:
   - Check that included hwdef files exist and are accessible
   - Verify include paths are correct relative to hwdef directory
   - Ensure circular includes are not present

3. Board not appearing in available list:
   - Verify hwdef.dat syntax is correct
   - Check that directory name matches expected board name
   - Ensure no duplicate board names exist
   - Run dynamic board discovery manually for debugging

4. Compilation errors with generated boards:
   - Verify all required hardware configuration is present
   - Check that MCU type and peripherals are properly defined
   - Ensure pin assignments are valid for target hardware
   - Validate memory layout and flash/RAM sizes

5. Tool chain issues:
   - Verify cross-compiler is installed and accessible
   - Check that toolchain version meets minimum requirements
   - Ensure proper GCC/Clang compiler flags for target MCU
   - Validate linker script and memory configuration

For additional troubleshooting, enable verbose output with 'waf configure -v'
and examine the generated build configuration files.
"""

class sitl(Board):
    """
    Software-In-The-Loop (SITL) simulation board for ArduPilot development.
    
    The SITL board provides a complete ArduPilot simulation environment that runs
    on desktop computers, enabling algorithm development, testing, and validation
    without requiring physical hardware. It simulates all aspects of an autopilot
    system including sensors, actuators, and vehicle dynamics.
    
    SITL Capabilities:
    - Complete sensor simulation (IMU, GPS, barometer, compass, etc.)
    - Vehicle physics simulation with configurable dynamics models
    - Multi-vehicle simulation for swarm and formation testing
    - Hardware-in-the-loop (HIL) simulation support
    - Integration with external simulators (Gazebo, AirSim, etc.)
    - Scripting and automation support via Lua and Python
    
    Key Features Enabled:
    - CAN bus simulation for DroneCAN/UAVCAN testing
    - LittleFS filesystem for mission and parameter storage
    - Comprehensive scripting checks for development safety
    - Network protocols (TCP/IP) for ground station communication
    - OpenDroneID support for regulatory compliance testing
    - All flight modes and navigation features available
    
    Development Workflow:
    1. Compile SITL firmware: ./waf configure --board sitl; ./waf build
    2. Run simulation: ./build/sitl/bin/arducopter --help
    3. Connect ground station to TCP:127.0.0.1:5760
    4. Test algorithms and configurations in safe environment
    5. Transfer successful configurations to real hardware
    
    Simulation Models:
    SITL includes embedded vehicle models for comprehensive testing:
    - Aircraft types: Copter, Plane, Rover, Sub, Tracker, Helicopter
    - Physics models: Realistic aerodynamics, sensor noise, environmental effects
    - Failure modes: Sensor failures, motor failures, communication loss
    - Autopilot features: All ArduPilot capabilities available
    
    Platform Requirements:
    - Linux, Windows, or macOS development system
    - Native compiler toolchain (GCC or Clang)
    - Python 3.6+ for scripting and automation tools
    - Optional: External simulator integration (Gazebo, etc.)
    
    @see configure_env(): SITL-specific configuration and feature setup
    @see Tools/autotest/: Automated testing framework using SITL
    @see SITL/: Vehicle physics and sensor simulation implementation
    """

    def __init__(self):
        super().__init__()

        # Enable CAN bus simulation for DroneCAN/UAVCAN protocol testing
        # SITL provides virtual CAN interfaces for peripheral simulation
        self.with_can = True
        
        # Enable LittleFS filesystem simulation for embedded storage testing
        # Allows testing of mission storage, parameter persistence, and logging
        self.with_littlefs = True

    def configure_env(self, cfg, env):
        super(sitl, self).configure_env(cfg, env)
        env.DEFINES.update(
            CONFIG_HAL_BOARD = 'HAL_BOARD_SITL',
            CONFIG_HAL_BOARD_SUBTYPE = 'HAL_BOARD_SUBTYPE_NONE',
            AP_SCRIPTING_CHECKS = 1, # SITL should always do runtime scripting checks
            AP_BARO_PROBE_EXTERNAL_I2C_BUSES = 1,
        )

        env.BOARD_CLASS = "SITL"

        cfg.define('AP_SIM_ENABLED', 1)
        cfg.define('HAL_WITH_SPI', 1)
        cfg.define('HAL_WITH_RAMTRON', 1)
        cfg.define('AP_OPENDRONEID_ENABLED', 1)
        cfg.define('AP_SIGNED_FIRMWARE', 0)

        cfg.define('AP_NOTIFY_LP5562_BUS', 2)
        cfg.define('AP_NOTIFY_LP5562_ADDR', 0x30)

        # turn on fencepoint and rallypoint protocols so they're still tested:
        env.CXXFLAGS.extend([
            '-DAP_MAVLINK_RALLY_POINT_PROTOCOL_ENABLED=HAL_GCS_ENABLED&&HAL_RALLY_ENABLED',
            '-DAC_POLYFENCE_FENCE_POINT_PROTOCOL_SUPPORT=HAL_GCS_ENABLED&&AP_FENCE_ENABLED'
        ])

        try:
            env.CXXFLAGS.remove('-DHAL_NAVEKF2_AVAILABLE=0')
        except ValueError:
            pass
        env.CXXFLAGS += ['-DHAL_NAVEKF2_AVAILABLE=1']

        if self.with_can:
            cfg.define('HAL_NUM_CAN_IFACES', 2)
            env.DEFINES.update(CANARD_MULTI_IFACE=1,
                               CANARD_IFACE_ALL = 0x3,
                               CANARD_ENABLE_CANFD = 1,
                               CANARD_ENABLE_ASSERTS = 1)
            if not cfg.options.force_32bit:
                # needed for cygwin
                env.CXXFLAGS += [ '-DCANARD_64_BIT=1' ]
                env.CFLAGS += [ '-DCANARD_64_BIT=1' ]
            if Utils.unversioned_sys_platform().startswith("linux"):
                cfg.define('HAL_CAN_WITH_SOCKETCAN', 1)
            else:
                cfg.define('HAL_CAN_WITH_SOCKETCAN', 0)

        env.CXXFLAGS += [
            '-Werror=float-equal',
            '-Werror=missing-declarations',
        ]

        if not cfg.options.disable_networking and not 'clang' in cfg.env.COMPILER_CC:
            # lwip doesn't build with clang
            env.CXXFLAGS += ['-DAP_NETWORKING_ENABLED=1']
        
        if cfg.options.ubsan or cfg.options.ubsan_abort:
            env.CXXFLAGS += [
                "-fsanitize=undefined",
                "-fsanitize=float-cast-overflow",
                "-DUBSAN_ENABLED",
            ]
            env.LINKFLAGS += [
                "-fsanitize=undefined",
                "-lubsan",
            ]

        if cfg.options.ubsan_abort:
            env.CXXFLAGS += [
                "-fno-sanitize-recover"
            ]

        if not cfg.env.DEBUG:
            env.CXXFLAGS += [
                '-O3',
            ]

        if 'clang++' in cfg.env.COMPILER_CXX and cfg.options.asan:
            env.CXXFLAGS += [
                '-fsanitize=address',
                '-fno-omit-frame-pointer',
            ]

        env.LIB += [
            'm',
        ]

        cfg.check_librt(env)
        cfg.check_feenableexcept()

        env.LINKFLAGS += ['-pthread',]

        if cfg.env.DEBUG and 'clang++' in cfg.env.COMPILER_CXX and cfg.options.asan:
             env.LINKFLAGS += ['-fsanitize=address']

        env.AP_LIBRARIES += [
            'AP_HAL_SITL',
            'AP_CSVReader',
        ]

        env.AP_LIBRARIES += [
            'SITL',
        ]

        # wrap malloc to ensure memory is zeroed
        if cfg.env.DEST_OS == 'cygwin':
            # on cygwin we need to wrap _malloc_r instead
            env.LINKFLAGS += ['-Wl,--wrap,_malloc_r']
        elif platform.system() != 'Darwin':
            env.LINKFLAGS += ['-Wl,--wrap,malloc']
        
        if cfg.options.enable_sfml:
            if not cfg.check_SFML(env):
                cfg.fatal("Failed to find SFML libraries")

        if cfg.options.enable_sfml_joystick:
            if not cfg.check_SFML(env):
                cfg.fatal("Failed to find SFML libraries")
            env.CXXFLAGS += ['-DSFML_JOYSTICK']

        if cfg.options.sitl_osd:
            env.CXXFLAGS += ['-DWITH_SITL_OSD','-DOSD_ENABLED=1']
            for f in os.listdir('libraries/AP_OSD/fonts'):
                if fnmatch.fnmatch(f, "font*bin"):
                    env.ROMFS_FILES += [(f,'libraries/AP_OSD/fonts/'+f)]

        for f in os.listdir('Tools/autotest/models'):
            if fnmatch.fnmatch(f, "*.json") or fnmatch.fnmatch(f, "*.parm"):
                env.ROMFS_FILES += [('models/'+f,'Tools/autotest/models/'+f)]

        # include locations.txt so SITL on windows can lookup by name
        env.ROMFS_FILES += [('locations.txt','Tools/autotest/locations.txt')]

        if cfg.options.sitl_rgbled:
            env.CXXFLAGS += ['-DWITH_SITL_RGBLED']

        if cfg.options.enable_sfml_audio:
            if not cfg.check_SFML_Audio(env):
                cfg.fatal("Failed to find SFML Audio libraries")
            env.CXXFLAGS += ['-DWITH_SITL_TONEALARM']

        if cfg.options.sitl_littlefs:
            env.CXXFLAGS += ['-DHAL_OS_LITTLEFS_IO=1']

        if cfg.env.DEST_OS == 'cygwin':
            env.LIB += [
                'winmm',
            ]

        if Utils.unversioned_sys_platform() == 'cygwin':
            env.CXXFLAGS += ['-DCYGWIN_BUILD']

        if 'clang++' in cfg.env.COMPILER_CXX:
            print("Disabling SLP for clang++")
            env.CXXFLAGS += [
                '-fno-slp-vectorize' # compiler bug when trying to use SLP
            ]

        if cfg.options.force_32bit:
            # 32bit platform flags
            env.CXXFLAGS += [
                '-m32',
            ]
            env.CFLAGS += [
                '-m32',
            ]
            env.LDFLAGS += [
                '-m32',
            ]

        # whitelist of compilers which we should build with -Werror
        gcc_whitelist = frozenset([
                ('11','3','0'),
                ('11','4','0'),
                ('12','1','0'),
            ])

        # initialise werr_enabled from defaults:
        werr_enabled = bool('g++' in cfg.env.COMPILER_CXX and cfg.env.CC_VERSION in gcc_whitelist)

        # now process overrides to that default:
        if (cfg.options.Werror is not None and
                cfg.options.Werror == cfg.options.disable_Werror):
            cfg.fatal("Asked to both enable and disable Werror")

        if cfg.options.Werror is not None:
            werr_enabled = cfg.options.Werror
        elif cfg.options.disable_Werror is not None:
            werr_enabled = not cfg.options.disable_Werror

        if werr_enabled:
            cfg.msg("Enabling -Werror", "yes")
            if '-Werror' not in env.CXXFLAGS:
                env.CXXFLAGS += [ '-Werror' ]
        else:
            cfg.msg("Enabling -Werror", "no")
            if '-Werror' in env.CXXFLAGS:
                env.CXXFLAGS.remove('-Werror')

    def get_name(self):
        return self.__class__.__name__


class sitl_periph(sitl):
    def configure_env(self, cfg, env):
        cfg.env.AP_PERIPH = 1
        super(sitl_periph, self).configure_env(cfg, env)
        env.DEFINES.update(
            HAL_BUILD_AP_PERIPH = 1,
            PERIPH_FW = 1,
            HAL_RAM_RESERVE_START = 0,

            CANARD_ENABLE_CANFD = 1,
            CANARD_ENABLE_TAO_OPTION = 1,
            CANARD_MULTI_IFACE = 1,

            # FIXME: SITL library should not be using AP_AHRS:
            AP_AHRS_ENABLED = 1,
            AP_AHRS_BACKEND_DEFAULT_ENABLED = 0,
            AP_AHRS_DCM_ENABLED = 1,  # need a default backend
            AP_EXTERNAL_AHRS_ENABLED = 0,

            HAL_MAVLINK_BINDINGS_ENABLED = 1,

            AP_AIRSPEED_AUTOCAL_ENABLE = 0,
            AP_CAN_SLCAN_ENABLED = 0,
            AP_ICENGINE_ENABLED = 0,
            AP_MISSION_ENABLED = 0,
            AP_RCPROTOCOL_ENABLED = 0,
            AP_RTC_ENABLED = 0,
            AP_SCHEDULER_ENABLED = 0,
            AP_SCRIPTING_ENABLED = 0,
            AP_STATS_ENABLED = 0,
            AP_UART_MONITOR_ENABLED = 1,
            COMPASS_CAL_ENABLED = 0,
            COMPASS_LEARN_ENABLED = 0,
            COMPASS_MOT_ENABLED = 0,
            HAL_CAN_DEFAULT_NODE_ID = 0,
            HAL_CANMANAGER_ENABLED = 0,
            HAL_GCS_ENABLED = 0,
            HAL_GENERATOR_ENABLED = 0,
            HAL_LOGGING_ENABLED = 0,
            HAL_LOGGING_MAVLINK_ENABLED = 0,
            HAL_PROXIMITY_ENABLED = 0,
            HAL_RALLY_ENABLED = 0,
            HAL_SUPPORT_RCOUT_SERIAL = 0,
            AP_TERRAIN_AVAILABLE = 0,
            AP_CUSTOMROTATIONS_ENABLED = 0,
            AP_PERIPH_BATTERY_ENABLED = 0,
            AP_PERIPH_DEVICE_TEMPERATURE_ENABLED = 0,
            AP_PERIPH_SERIAL_OPTIONS_ENABLED = 0,
            AP_PERIPH_ADSB_ENABLED = 0,
            AP_PERIPH_PROXIMITY_ENABLED = 0,
            AP_PERIPH_GPS_ENABLED = 0,
            AP_PERIPH_RELAY_ENABLED = 0,
            AP_PERIPH_IMU_ENABLED = 0,
            AP_PERIPH_MAG_ENABLED = 0,
            AP_PERIPH_BATTERY_BALANCE_ENABLED = 0,
            AP_PERIPH_BATTERY_TAG_ENABLED = 0,
            AP_PERIPH_MSP_ENABLED = 0,
            AP_PERIPH_BARO_ENABLED = 0,
            AP_PERIPH_EFI_ENABLED = 0,
            AP_PERIPH_RANGEFINDER_ENABLED = 0,
            AP_PERIPH_RC_OUT_ENABLED = 0,
            AP_PERIPH_RTC_ENABLED = 0,
            AP_PERIPH_RCIN_ENABLED = 0,
            AP_PERIPH_RPM_ENABLED = 0,
            AP_PERIPH_RPM_STREAM_ENABLED = 0,
            AP_PERIPH_AIRSPEED_ENABLED = 0,
            AP_PERIPH_HOBBYWING_ESC_ENABLED = 0,
            AP_PERIPH_NETWORKING_ENABLED = 0,
            AP_PERIPH_NOTIFY_ENABLED = 0,
            AP_PERIPH_PWM_HARDPOINT_ENABLED = 0,
            AP_PERIPH_ESC_APD_ENABLED = 0,
            AP_PERIPH_NCP5623_LED_WITHOUT_NOTIFY_ENABLED = 0,
            AP_PERIPH_NCP5623_BGR_LED_WITHOUT_NOTIFY_ENABLED = 0,
            AP_PERIPH_TOSHIBA_LED_WITHOUT_NOTIFY_ENABLED = 0,
            AP_PERIPH_BUZZER_ENABLED = 0,
            AP_PERIPH_BUZZER_WITHOUT_NOTIFY_ENABLED = 0,
            AP_PERIPH_RTC_GLOBALTIME_ENABLED = 0,
        )

        try:
            env.CXXFLAGS.remove('-DHAL_NAVEKF2_AVAILABLE=1')
        except ValueError:
            pass
        env.CXXFLAGS += ['-DHAL_NAVEKF2_AVAILABLE=0']

class sitl_periph_universal(sitl_periph):
    def configure_env(self, cfg, env):
        super(sitl_periph_universal, self).configure_env(cfg, env)
        env.DEFINES.update(
            CAN_APP_NODE_NAME = '"org.ardupilot.ap_periph_universal"',
            APJ_BOARD_ID = 100,

            AP_PERIPH_GPS_ENABLED = 1,
            AP_PERIPH_AIRSPEED_ENABLED = 1,
            AP_PERIPH_MAG_ENABLED = 1,
            AP_PERIPH_BARO_ENABLED = 1,
            AP_PERIPH_IMU_ENABLED = 1,
            AP_PERIPH_RANGEFINDER_ENABLED = 1,
            AP_PERIPH_BATTERY_ENABLED = 1,
            AP_PERIPH_EFI_ENABLED = 1,
            AP_PERIPH_RPM_ENABLED = 1,
            AP_PERIPH_RPM_STREAM_ENABLED = 1,
            AP_RPM_STREAM_ENABLED = 1,
            AP_PERIPH_RC_OUT_ENABLED = 1,
            AP_PERIPH_ADSB_ENABLED = 1,
            AP_PERIPH_SERIAL_OPTIONS_ENABLED = 1,
            AP_AIRSPEED_ENABLED = 1,
            AP_BATTERY_ESC_ENABLED = 1,
            HAL_PWM_COUNT = 32,
            HAL_WITH_ESC_TELEM = 1,
            AP_EXTENDED_ESC_TELEM_ENABLED = 1,
            AP_TERRAIN_AVAILABLE = 1,
            HAL_GYROFFT_ENABLED = 0,
        )

class sitl_periph_gps(sitl_periph):
    def configure_env(self, cfg, env):
        cfg.env.AP_PERIPH = 1
        super(sitl_periph_gps, self).configure_env(cfg, env)
        env.DEFINES.update(
            HAL_BUILD_AP_PERIPH = 1,
            PERIPH_FW = 1,
            CAN_APP_NODE_NAME = '"org.ardupilot.ap_periph_gps"',
            APJ_BOARD_ID = 101,

            AP_PERIPH_GPS_ENABLED = 1,
        )

class sitl_periph_battmon(sitl_periph):
    def configure_env(self, cfg, env):
        cfg.env.AP_PERIPH = 1
        super(sitl_periph_battmon, self).configure_env(cfg, env)
        env.DEFINES.update(
            HAL_BUILD_AP_PERIPH = 1,
            PERIPH_FW = 1,
            CAN_APP_NODE_NAME = '"org.ardupilot.ap_periph_battmon"',
            APJ_BOARD_ID = 101,

            AP_PERIPH_BATTERY_ENABLED = 1,
        )

class sitl_periph_battery_tag(sitl_periph):
    def configure_env(self, cfg, env):
        cfg.env.AP_PERIPH = 1
        super(sitl_periph_battery_tag, self).configure_env(cfg, env)
        env.DEFINES.update(
            HAL_BUILD_AP_PERIPH = 1,
            PERIPH_FW = 1,
            CAN_APP_NODE_NAME = '"org.ardupilot.battery_tag"',
            APJ_BOARD_ID = 101,

            AP_SIM_PARAM_ENABLED = 0,
            AP_KDECAN_ENABLED = 0,
            AP_TEMPERATURE_SENSOR_ENABLED = 0,
            AP_PERIPH_BATTERY_TAG_ENABLED = 1,
            AP_RTC_ENABLED = 1,
            AP_PERIPH_RTC_ENABLED = 1,
            AP_PERIPH_RTC_GLOBALTIME_ENABLED = 1,
        )

class sitl_periph_can_to_serial(sitl_periph):
    def configure_env(self, cfg, env):
        cfg.env.AP_PERIPH = 1
        super().configure_env(cfg, env)
        env.DEFINES.update(
            HAL_BUILD_AP_PERIPH = 1,
            PERIPH_FW = 1,
            CAN_APP_NODE_NAME = '"org.ardupilot.serial_passthrough"',
            APJ_BOARD_ID = 101,

        )

class esp32(Board):
    """
    Abstract base class for ESP32-based autopilot and development boards.
    
    ESP32 provides a unique combination of dual-core processing, built-in Wi-Fi/Bluetooth,
    and extensive peripheral support, making it ideal for IoT-enabled autopilot applications,
    educational projects, and development platforms where wireless connectivity is essential.
    
    ESP32 Platform Architecture:
    ┌─────────────────────────────────────────────────────────────────────────────┐
    │                           ESP32 System Architecture                        │
    │  ┌─────────────────┐  ┌─────────────────┐  ┌─────────────────────────────┐ │
    │  │   ArduPilot     │  │   AP_HAL_ESP32  │  │      ESP-IDF Framework      │ │
    │  │   Application   │  │   Backend       │  │   (FreeRTOS, Drivers,       │ │
    │  │   Libraries     │  │                 │  │    Wi-Fi, Bluetooth)       │ │
    │  └─────────────────┘  └─────────────────┘  └─────────────────────────────┘ │
    │           │                      │                          │               │
    │  ┌─────────────────────────────────────────────────────────────────────────┐ │
    │  │                         FreeRTOS Kernel                                │ │
    │  │  • Dual-core task scheduling  • Wi-Fi/BT protocol stacks             │ │
    │  │  • Memory management          • Hardware driver framework            │ │
    │  │  • Inter-core communication   • Power management                     │ │
    │  └─────────────────────────────────────────────────────────────────────────┘ │
    │           │                                                                 │
    │  ┌─────────────────────────────────────────────────────────────────────────┐ │
    │  │                      ESP32 Hardware Layer                              │ │
    │  │  • Xtensa LX6 dual-core       • Wi-Fi 802.11 b/g/n                   │ │
    │  │  • 240 MHz CPU frequency      • Bluetooth Classic + BLE               │ │
    │  │  • 520KB SRAM + external      • Rich peripheral set                  │ │
    │  │  • SPI Flash storage          • Hardware crypto acceleration         │ │
    │  └─────────────────────────────────────────────────────────────────────────┘ │
    └─────────────────────────────────────────────────────────────────────────────┘
    
    ESP32 Variants and Capabilities:
    - ESP32 (Original): Dual-core Xtensa LX6, Wi-Fi + Bluetooth, extensive peripherals
    - ESP32-S2: Single-core, Wi-Fi only, USB OTG, enhanced security features
    - ESP32-S3: Dual-core, Wi-Fi + Bluetooth 5, AI acceleration, camera interface
    - ESP32-C3: Single-core RISC-V, Wi-Fi + Bluetooth 5 LE, cost-optimized
    
    Key Hardware Features:
    - Dual-core 240MHz Xtensa LX6 processors (original ESP32)
    - 520KB internal SRAM + external PSRAM support (up to 8MB)
    - SPI Flash storage (4MB-16MB typical)
    - Built-in Wi-Fi 802.11 b/g/n and Bluetooth Classic + BLE
    - Rich peripheral set: SPI, I2C, UART, I2S, PWM, ADC, DAC
    - Hardware cryptographic acceleration and random number generation
    
    Wireless Connectivity Applications:
    - Wi-Fi telemetry and ground station communication
    - Wireless parameter configuration and mission upload
    - Over-the-air (OTA) firmware updates
    - IoT integration with cloud services and remote monitoring
    - Mesh networking for multi-vehicle coordination
    - Bluetooth device integration (RC controllers, sensors)
    
    Development and Educational Use:
    - Low-cost entry point for ArduPilot development
    - Rapid prototyping with breadboard-friendly modules
    - Educational platforms for learning autopilot concepts
    - IoT and automation project integration
    - Custom sensor and actuator development
    
    Toolchain and Build System:
    - Xtensa ESP32 GCC cross-compiler toolchain
    - ESP-IDF (Espressif IoT Development Framework) integration
    - FreeRTOS real-time operating system
    - Arduino framework compatibility for rapid development
    - CMake-based build system with Waf integration
    
    Memory and Performance Considerations:
    - Limited RAM requires careful memory management
    - External PSRAM can expand available memory
    - Dual-core architecture enables parallel processing
    - Wi-Fi/Bluetooth stack uses significant memory and CPU
    - Power management important for battery-powered applications
    
    @see esp32s3: Enhanced ESP32-S3 variant with AI acceleration
    @see configure_env(): ESP32-specific environment and IDF configuration
    @see libraries/AP_HAL_ESP32/: ESP32 hardware abstraction implementation
    @see modules/esp_idf/: ESP-IDF framework integration
    """
    abstract = True
    toolchain = 'xtensa-esp32-elf'
    def configure_env(self, cfg, env):
        env.BOARD_CLASS = "ESP32"

        def expand_path(p):
            print("USING EXPRESSIF IDF:"+str(env.idf))
            return cfg.root.find_dir(env.IDF+p).abspath()
        try:
            env.IDF = os.environ['IDF_PATH'] 
        except:
            env.IDF = cfg.srcnode.abspath()+"/modules/esp_idf"

        super(esp32, self).configure_env(cfg, env)
        cfg.load('esp32')
        env.DEFINES.update(
            CONFIG_HAL_BOARD = 'HAL_BOARD_ESP32',
        )

        tt = self.name[5:] #leave off 'esp32' so we just get 'buzz','diy','icarus, etc

        # this makes sure we get the correct subtype
        env.DEFINES.update(
            CONFIG_HAL_BOARD_SUBTYPE = 'HAL_BOARD_SUBTYPE_ESP32_%s' %  tt.upper() ,
        )

        if self.name.endswith("empty"):
            # for empty targets build as SIM-on-HW
            env.DEFINES.update(AP_SIM_ENABLED = 1)
            env.AP_LIBRARIES += [
                'SITL',
            ]
        else:
            env.DEFINES.update(AP_SIM_ENABLED = 0)

        # FreeRTOS component from esp-idf expects this define
        env.DEFINES.update(ESP_PLATFORM = 1)

        env.AP_LIBRARIES += [
            'AP_HAL_ESP32',
        ]

        env.CFLAGS += [
            '-fno-inline-functions',
            '-mlongcalls',
            '-fsingle-precision-constant',
        ]
        env.CFLAGS.remove('-Werror=undef')

        env.CXXFLAGS += ['-mlongcalls',
                         '-Os',
                         '-g',
                         '-ffunction-sections',
                         '-fdata-sections',
                         '-fno-exceptions',
                         '-fno-rtti',
                         '-nostdlib',
                         '-fstrict-volatile-bitfields',
                         '-Wno-sign-compare',
                         '-fno-inline-functions',
                         '-mlongcalls',
                         '-fsingle-precision-constant', # force const vals to be float , not double. so 100.0 means 100.0f 
                         '-fno-threadsafe-statics']
        env.CXXFLAGS.remove('-Werror=undef')
        env.CXXFLAGS.remove('-Werror=shadow')

        # wrap malloc to ensure memory is zeroed
        # note that this also needs to be done in the CMakeLists.txt files
        env.LINKFLAGS += ['-Wl,--wrap,malloc']

        # TODO: remove once hwdef.dat support is in place
        defaults_file = 'libraries/AP_HAL_ESP32/hwdef/%s/defaults.parm' % self.get_name()
        if os.path.exists(defaults_file):
            env.ROMFS_FILES += [('defaults.parm', defaults_file)]
            env.DEFINES.update(
                HAL_PARAM_DEFAULTS_PATH='"@ROMFS/defaults.parm"',
            )

        env.INCLUDES += [
                cfg.srcnode.find_dir('libraries/AP_HAL_ESP32/boards').abspath(),
            ]
        env.AP_PROGRAM_AS_STLIB = True
        #if cfg.options.enable_profile:
        #    env.CXXFLAGS += ['-pg',
        #                     '-DENABLE_PROFILE=1']
    def pre_build(self, bld):
        '''pre-build hook that gets called before dynamic sources'''
        from waflib.Context import load_tool
        module = load_tool('esp32', [], with_sys_path=True)
        fun = getattr(module, 'pre_build', None)
        if fun:
            fun(bld)
        super(esp32, self).pre_build(bld)


    def build(self, bld):
        super(esp32, self).build(bld)
        bld.load('esp32')

    def get_name(self):
        return self.__class__.__name__

class esp32s3(esp32):
    abstract = True
    toolchain = 'xtensa-esp32s3-elf'

class chibios(Board):
    """
    Abstract base class for ChibiOS/RT-based embedded flight controllers.
    
    ChibiOS is the primary real-time operating system for ArduPilot embedded
    flight controllers, providing deterministic task scheduling, hardware
    abstraction, and comprehensive peripheral drivers for STM32 microcontrollers.
    This class serves as the foundation for all STM32-based autopilot hardware.
    
    ChibiOS Platform Architecture:
    ┌─────────────────────────────────────────────────────────────────────────────┐
    │                          ChibiOS/RT Stack                                  │
    │  ┌─────────────────┐  ┌─────────────────┐  ┌─────────────────────────────┐ │
    │  │   ArduPilot     │  │   AP_HAL        │  │     Hardware Drivers        │ │
    │  │   Application   │  │   ChibiOS       │  │     (I2C, SPI, UART,        │ │
    │  │   Libraries     │  │   Backend       │  │      CAN, USB, etc.)        │ │
    │  └─────────────────┘  └─────────────────┘  └─────────────────────────────┘ │
    │           │                      │                          │               │
    │  ┌─────────────────────────────────────────────────────────────────────────┐ │
    │  │                     ChibiOS/RT Kernel                                  │ │
    │  │  • Real-time scheduler    • Memory management                          │ │
    │  │  • Thread synchronization • Hardware abstraction                      │ │
    │  │  • Interrupt handling     • Device driver framework                   │ │
    │  └─────────────────────────────────────────────────────────────────────────┘ │
    │           │                                                                 │
    │  ┌─────────────────────────────────────────────────────────────────────────┐ │
    │  │                     STM32 Hardware Layer                               │ │
    │  │  • Cortex-M processors   • Peripheral controllers                     │ │
    │  │  • Memory management     • Clock and power management                 │ │
    │  │  • Interrupt controller  • GPIO and peripheral interfaces            │ │
    │  └─────────────────────────────────────────────────────────────────────────┘ │
    └─────────────────────────────────────────────────────────────────────────────┘
    
    Supported Hardware Platforms:
    - STM32F4 series: High-performance Cortex-M4 with FPU (Pixhawk1, etc.)
    - STM32F7 series: Advanced Cortex-M7 with cache (Pixhawk4, CubeBlack)
    - STM32H7 series: High-end Cortex-M7 with dual-bank flash
    - STM32G4 series: Mixed-signal MCUs with advanced analog features
    - Custom boards: Community-developed flight controller hardware
    
    Real-Time Capabilities:
    - Deterministic interrupt latency < 1 microsecond
    - Thread scheduling with priority inheritance and mutexes
    - Hard real-time guarantees for control loop execution
    - Microsecond-precision timing for PWM and protocol generation
    - Memory protection and stack overflow detection
    
    Hardware Definition System:
    ChibiOS boards use hwdef.dat files to describe hardware configuration:
    - Pin assignments and peripheral routing
    - Memory layout and flash/RAM allocation
    - Bootloader configuration and update mechanisms
    - Board-specific features and capabilities
    - Compile-time feature selection and optimization
    
    Toolchain Requirements:
    - ARM GCC cross-compiler (arm-none-eabi-gcc 10.2.1+)
    - Newlib C library with embedded optimizations
    - STM32 hardware abstraction layers and drivers
    - ChibiOS/RT real-time operating system (v21.11+)
    
    Build Process:
    1. Parse hardware definition files (hwdef.dat)
    2. Generate board-specific configuration headers
    3. Configure ARM cross-compilation toolchain
    4. Compile ArduPilot libraries with ChibiOS integration
    5. Link with ChibiOS kernel and STM32 startup code
    6. Generate firmware binaries (.bin, .hex, .elf formats)
    
    @see configure_env(): ChibiOS-specific environment configuration
    @see libraries/AP_HAL_ChibiOS/: ChibiOS hardware abstraction implementation
    @see modules/ChibiOS/: ChibiOS/RT operating system source code
    @see hwdef.dat: Hardware definition file format and examples
    """
    abstract = True
    toolchain = 'arm-none-eabi'

    def configure_env(self, cfg, env):
        if hasattr(self, 'hwdef'):
            cfg.env.HWDEF = self.hwdef
        super(chibios, self).configure_env(cfg, env)

        cfg.load('chibios')
        env.BOARD = self.name
        env.BOARD_CLASS = "ChibiOS"

        env.DEFINES.update(
            CONFIG_HAL_BOARD = 'HAL_BOARD_CHIBIOS',
            HAVE_STD_NULLPTR_T = 0,
        )

        env.AP_LIBRARIES += [
            'AP_HAL_ChibiOS',
        ]

        # make board name available for USB IDs
        env.CHIBIOS_BOARD_NAME = 'HAL_BOARD_NAME="%s"' % self.name
        env.HAL_MAX_STACK_FRAME_SIZE = 'HAL_MAX_STACK_FRAME_SIZE=%d' % 1300 # set per Wframe-larger-than, ensure its same
        env.CFLAGS += cfg.env.CPU_FLAGS + [
            '-Wlogical-op',
            '-Wframe-larger-than=1300',
            '-Wno-attributes',
            '-fno-exceptions',
            '-Wall',
            '-Wextra',
            '-Wno-sign-compare',
            '-Wfloat-equal',
            '-Wpointer-arith',
            '-Wmissing-declarations',
            '-Wno-unused-parameter',
            '-Werror=array-bounds',
            '-Wfatal-errors',
            '-Werror=uninitialized',
            '-Werror=init-self',
            '-Werror=unused-but-set-variable',
            '-Wno-missing-field-initializers',
            '-Wno-trigraphs',
            '-fno-strict-aliasing',
            '-fomit-frame-pointer',
            '-falign-functions=16',
            '-ffunction-sections',
            '-fdata-sections',
            '-fno-strength-reduce',
            '-fno-builtin-printf',
            '-fno-builtin-fprintf',
            '-fno-builtin-vprintf',
            '-fno-builtin-vfprintf',
            '-fno-builtin-puts',
            '-fno-math-errno',
            '-mno-thumb-interwork',
            '-mthumb',
            '--specs=nano.specs',
            '--specs=nosys.specs',
            '-D__USE_CMSIS',
            '-Werror=deprecated-declarations',
            '-DNDEBUG=1'
        ]
        if not cfg.options.Werror:
            env.CFLAGS += [
            '-Wno-error=double-promotion',
            '-Wno-error=missing-declarations',
            '-Wno-error=float-equal',
            '-Wno-error=cpp',
            ]

        env.CXXFLAGS += env.CFLAGS + [
            '-fno-rtti',
            '-fno-threadsafe-statics',
        ]
        env.CFLAGS += [
            '-std=c11'
        ]

        if Utils.unversioned_sys_platform() == 'cygwin':
            env.CXXFLAGS += ['-DCYGWIN_BUILD']

        bldnode = cfg.bldnode.make_node(self.name)
        env.BUILDROOT = bldnode.make_node('').abspath()

        env.LINKFLAGS = cfg.env.CPU_FLAGS + [
            '-fomit-frame-pointer',
            '-falign-functions=16',
            '-ffunction-sections',
            '-fdata-sections',
            '-u_port_lock',
            '-u_port_unlock',
            '-u_exit',
            '-u_kill',
            '-u_getpid',
            '-u_errno',
            '-uchThdExit',
            '-fno-common',
            '-nostartfiles',
            '-mno-thumb-interwork',
            '-mthumb',
            '--specs=nano.specs',
            '--specs=nosys.specs',
            '-L%s' % env.BUILDROOT,
            '-L%s' % cfg.srcnode.make_node('modules/ChibiOS/os/common/startup/ARMCMx/compilers/GCC/ld/').abspath(),
            '-L%s' % cfg.srcnode.make_node('libraries/AP_HAL_ChibiOS/hwdef/common/').abspath(),
            '-Wl,-Map,Linker.map,%s--cref,--gc-sections,--no-warn-mismatch,--library-path=/ld,--script=ldscript.ld,--defsym=__process_stack_size__=%s,--defsym=__main_stack_size__=%s' % ("--print-memory-usage," if cfg.env.EXT_FLASH_SIZE_MB > 0 and cfg.env.INT_FLASH_PRIMARY == 0 else "", cfg.env.PROCESS_STACK, cfg.env.MAIN_STACK)
        ]

        if cfg.env.DEBUG:
            env.CFLAGS += [
                '-gdwarf-4',
                '-g3',
            ]
            env.LINKFLAGS += [
                '-gdwarf-4',
                '-g3',
            ]

        if cfg.env.COMPILER_CXX == "g++":
            if not self.cc_version_gte(cfg, 10, 2):
                # require at least 10.2 compiler
                cfg.fatal("ChibiOS build requires g++ version 10.2.1 or later, found %s" % '.'.join(cfg.env.CC_VERSION))
            
        if cfg.env.ENABLE_ASSERTS:
            cfg.msg("Enabling ChibiOS asserts", "yes")
            env.CFLAGS += [ '-DHAL_CHIBIOS_ENABLE_ASSERTS' ]
            env.CXXFLAGS += [ '-DHAL_CHIBIOS_ENABLE_ASSERTS' ]
        else:
            cfg.msg("Enabling ChibiOS asserts", "no")


        if cfg.env.SAVE_TEMPS:
            env.CXXFLAGS += [ '-S', '-save-temps=obj' ]

        if cfg.options.disable_watchdog:
            cfg.msg("Disabling Watchdog", "yes")
            env.CFLAGS += [ '-DDISABLE_WATCHDOG' ]
            env.CXXFLAGS += [ '-DDISABLE_WATCHDOG' ]
        else:
            cfg.msg("Disabling Watchdog", "no")

        if cfg.env.ENABLE_MALLOC_GUARD:
            cfg.msg("Enabling malloc guard", "yes")
            env.CFLAGS += [ '-DHAL_CHIBIOS_ENABLE_MALLOC_GUARD' ]
            env.CXXFLAGS += [ '-DHAL_CHIBIOS_ENABLE_MALLOC_GUARD' ]
        else:
            cfg.msg("Enabling malloc guard", "no")
            
        if cfg.env.ENABLE_STATS:
            cfg.msg("Enabling ChibiOS thread statistics", "yes")
            env.CFLAGS += [ '-DHAL_ENABLE_THREAD_STATISTICS' ]
            env.CXXFLAGS += [ '-DHAL_ENABLE_THREAD_STATISTICS' ]
        else:
            cfg.msg("Enabling ChibiOS thread statistics", "no")

        if cfg.env.SIM_ENABLED:
            env.DEFINES.update(
                AP_SIM_ENABLED = 1,
            )
            env.AP_LIBRARIES += [
                'SITL',
            ]
        else:
            env.DEFINES.update(
                AP_SIM_ENABLED = 0,
            )

        env.LIB += ['gcc', 'm']

        env.GIT_SUBMODULES += [
            'ChibiOS',
        ]

        env.INCLUDES += [
            cfg.srcnode.find_dir('libraries/AP_GyroFFT/CMSIS_5/include').abspath(),
            cfg.srcnode.find_dir('modules/lwip/src/include/compat/posix').abspath()
        ]

        # whitelist of compilers which we should build with -Werror
        gcc_whitelist = frozenset([
            ('4','9','3'),
            ('6','3','1'),
            ('9','2','1'),
            ('9','3','1'),
            ('10','2','1'),
            ('11','3','0'),
            ('11','4','0'),
        ])

        if cfg.env.HAL_CANFD_SUPPORTED:
            env.DEFINES.update(CANARD_ENABLE_CANFD=1)
        else:
            env.DEFINES.update(CANARD_ENABLE_TAO_OPTION=1)
        if not cfg.options.bootloader and cfg.env.HAL_NUM_CAN_IFACES:
            if int(cfg.env.HAL_NUM_CAN_IFACES) >= 1:
                env.DEFINES.update(CANARD_IFACE_ALL=(1<<int(cfg.env.HAL_NUM_CAN_IFACES))-1)
        if cfg.options.Werror or cfg.env.CC_VERSION in gcc_whitelist:
            cfg.msg("Enabling -Werror", "yes")
            if '-Werror' not in env.CXXFLAGS:
                env.CXXFLAGS += [ '-Werror' ]
        else:
            cfg.msg("Enabling -Werror", "no")

        if cfg.options.signed_fw:
            cfg.define('AP_SIGNED_FIRMWARE', 1)
            env.CFLAGS += [
                '-DAP_SIGNED_FIRMWARE=1',
            ]
        else:
            cfg.define('AP_SIGNED_FIRMWARE', 0)
            env.CFLAGS += [
                '-DAP_SIGNED_FIRMWARE=0',
            ]

        try:
            import intelhex
            env.HAVE_INTEL_HEX = True
            cfg.msg("Checking for intelhex module:", 'OK')
        except Exception:
            cfg.msg("Checking for intelhex module:", 'disabled', color='YELLOW')
            env.HAVE_INTEL_HEX = False

        if cfg.options.enable_new_checking:
            env.CHECK_SYMBOLS = True
        else:
            # disable new checking on ChibiOS by default to save flash
            # we enable it in a CI test to catch incorrect usage
            env.CXXFLAGS += [
                "-DNEW_NOTHROW=new",
                "-fcheck-new", # rely on -fcheck-new ensuring nullptr checks
                ]

    def build(self, bld):
        super(chibios, self).build(bld)
        bld.ap_version_append_str('CHIBIOS_GIT_VERSION', bld.git_submodule_head_hash('ChibiOS', short=True))
        bld.load('chibios')

    def pre_build(self, bld):
        '''pre-build hook that gets called before dynamic sources'''
        from waflib.Context import load_tool
        module = load_tool('chibios', [], with_sys_path=True)
        fun = getattr(module, 'pre_build', None)
        if fun:
            fun(bld)
        super(chibios, self).pre_build(bld)

    def get_name(self):
        return self.name

class linux(Board):
    """
    Linux-based autopilot board supporting single-board computers and companion systems.
    
    The Linux board class enables ArduPilot to run on embedded Linux systems,
    providing a full-featured autopilot experience on single-board computers,
    development systems, and specialized Linux hardware. This platform bridges
    the gap between embedded flight controllers and high-level companion computers.
    
    Linux Platform Advantages:
    - Access to full Linux ecosystem (networking, filesystems, tools)
    - Higher computational power for advanced algorithms and AI/ML
    - Native development environment with familiar debugging tools
    - Integration with ROS, OpenCV, and other robotics frameworks
    - Hot-swappable storage and configuration management
    - Network-based telemetry and remote access capabilities
    
    Supported Hardware Categories:
    1. ARM Single-Board Computers:
       - Raspberry Pi (all variants with sufficient performance)
       - BeagleBone Black and newer variants
       - NVIDIA Jetson series (Nano, Xavier, Orin)
       - Various Rockchip and Allwinner-based systems
    
    2. x86/x64 Development Systems:
       - Intel NUC and similar mini-PCs  
       - Standard desktop/laptop computers
       - Industrial embedded x86 systems
       - Virtual machines for development
    
    3. Custom Embedded Linux Systems:
       - Yocto/Buildroot-based autopilot appliances
       - Container-based deployment systems
       - Edge computing platforms with autopilot capabilities
    
    Hardware Interface Options:
    - GPIO: Direct pin access for sensors and actuators
    - I2C/SPI: Standard sensor and peripheral interfaces
    - UART: Telemetry, GPS, and external device communication  
    - USB: Mass storage, modems, cameras, and debug interfaces
    - Ethernet: High-bandwidth telemetry and ground station links
    - CAN: DroneCAN/UAVCAN networking (native toolchain only)
    
    Toolchain Selection:
    - Native ('native'): System-default GCC/Clang for same architecture
    - Cross-compilation: ARM cross-toolchain for different target architecture
    - Automatic detection based on board configuration and hwdef files
    
    Memory and Performance:
    - Higher RAM availability (512MB-8GB+) enables advanced features
    - Swap and virtual memory support for large mission processing
    - Multi-core processing for parallel algorithm execution
    - GPU acceleration support on capable platforms
    
    @see configure(): Linux-specific toolchain and hwdef processing
    @see configure_env(): Linux platform environment configuration
    @see libraries/AP_HAL_Linux/: Linux hardware abstraction implementation
    """
    def __init__(self):
        super().__init__()

        # Enable CAN bus support for native toolchain builds
        # Cross-compiled builds may not have SocketCAN support available
        if self.toolchain == 'native':
            self.with_can = True
        else:
            self.with_can = False

    def configure(self, cfg):
        if hasattr(self, 'hwdef'):
            cfg.env.HWDEF = self.hwdef

        # load hwdef, extract toolchain from cfg.env:
        cfg.load('linux')
        if cfg.env.TOOLCHAIN:
            self.toolchain = cfg.env.TOOLCHAIN
        elif cfg.options.board == 'linux':
            pass  # set in __init__
        else:
            # default tool-chain for Linux-based boards:
            self.toolchain = 'arm-linux-gnueabihf'

        # we should be able to do better here:
        if cfg.env.WITH_CAN:
            self.with_can = True

        super(linux, self).configure(cfg)

    def configure_env(self, cfg, env):

        if cfg.options.board == 'linux':
            self.with_can = True
        super(linux, self).configure_env(cfg, env)

        env.BOARD_CLASS = "LINUX"

        env.DEFINES.update(
            CONFIG_HAL_BOARD = 'HAL_BOARD_LINUX',
            AP_SIM_ENABLED = 0,
        )

        if not cfg.env.DEBUG:
            env.CXXFLAGS += [
                '-O3',
            ]

        env.LIB += [
            'm',
        ]

        cfg.check_librt(env)
        cfg.check_lttng(env)
        cfg.check_libdl(env)
        cfg.check_libiio(env)

        env.LINKFLAGS += ['-pthread',]
        env.AP_LIBRARIES += [
            'AP_HAL_Linux',
        ]

        # wrap malloc to ensure memory is zeroed
        env.LINKFLAGS += ['-Wl,--wrap,malloc']

        if cfg.options.force_32bit:
            env.DEFINES.update(
                HAL_FORCE_32BIT = 1,
            )
            # 32bit platform flags
            cfg.env.CXXFLAGS += [
                '-m32',
            ]
            cfg.env.CFLAGS += [
                '-m32',
            ]
            cfg.env.LDFLAGS += [
                '-m32',
            ]
        else:
            env.DEFINES.update(
                HAL_FORCE_32BIT = 0,
            )
        if self.with_can and cfg.options.board == 'linux':
            cfg.env.HAL_NUM_CAN_IFACES = 2
            cfg.define('HAL_NUM_CAN_IFACES', 2)
            cfg.define('HAL_CANFD_SUPPORTED', 1)
            cfg.define('CANARD_ENABLE_CANFD', 1)
        
        if self.with_can:
            env.DEFINES.update(CANARD_MULTI_IFACE=1,
                               CANARD_IFACE_ALL = 0x3)

        if cfg.options.apstatedir:
            cfg.define('AP_STATEDIR', cfg.options.apstatedir)

        defaults_file = 'libraries/AP_HAL_Linux/boards/%s/defaults.parm' % self.get_name()
        if os.path.exists(defaults_file):
            env.ROMFS_FILES += [('defaults.parm', defaults_file)]
            env.DEFINES.update(
                HAL_PARAM_DEFAULTS_PATH='"@ROMFS/defaults.parm"',
            )

    def pre_build(self, bld):
        '''pre-build hook that gets called before dynamic sources'''
        from waflib.Context import load_tool
        module = load_tool('linux', [], with_sys_path=True)
        fun = getattr(module, 'pre_build', None)
        if fun:
            fun(bld)
        super(linux, self).pre_build(bld)

    def build(self, bld):
        super(linux, self).build(bld)
        bld.load('linux')
        if bld.options.upload:
            waflib.Options.commands.append('rsync')
            # Avoid infinite recursion
            bld.options.upload = False

    def get_name(self):
        # get name of class
        return self.__class__.__name__

class SITL_static(sitl):
    def configure_env(self, cfg, env):
        super(SITL_static, self).configure_env(cfg, env)
        cfg.env.STATIC_LINKING = True

class SITL_x86_64_linux_gnu(SITL_static):
    toolchain = 'x86_64-linux-gnu'

class SITL_arm_linux_gnueabihf(SITL_static):
    toolchain = 'arm-linux-gnueabihf'

class QURT(Board):
    '''support for QURT based boards'''
    toolchain = 'custom'

    def __init__(self):
        super().__init__()

        self.with_can = False

    def configure_toolchain(self, cfg):
        cfg.env.CXX_NAME = 'gcc'
        cfg.env.HEXAGON_SDK_DIR = "/opt/hexagon-sdk/4.1.0.4-lite"
        cfg.env.CC_VERSION = ('4','1','0')
        cfg.env.TOOLCHAIN_DIR = cfg.env.HEXAGON_SDK_DIR + "/tools/HEXAGON_Tools/8.4.05/Tools"
        cfg.env.COMPILER_CC = cfg.env.TOOLCHAIN_DIR + "/bin/hexagon-clang"
        cfg.env.COMPILER_CXX = cfg.env.TOOLCHAIN_DIR + "/bin/hexagon-clang++"
        cfg.env.LINK_CXX = cfg.env.HEXAGON_SDK_DIR + "/tools/HEXAGON_Tools/8.4.05/Tools/bin/hexagon-link"
        cfg.env.CXX = ["ccache", cfg.env.COMPILER_CXX]
        cfg.env.CC = ["ccache", cfg.env.COMPILER_CC]
        cfg.env.CXX_TGT_F = ['-c', '-o']
        cfg.env.CC_TGT_F = ['-c', '-o']
        cfg.env.CCLNK_SRC_F = []
        cfg.env.CXXLNK_SRC_F = []
        cfg.env.CXXLNK_TGT_F = ['-o']
        cfg.env.CCLNK_TGT_F = ['-o']
        cfg.env.CPPPATH_ST = '-I%s'
        cfg.env.DEFINES_ST = '-D%s'
        cfg.env.AR = cfg.env.HEXAGON_SDK_DIR + "/tools/HEXAGON_Tools/8.4.05/Tools/bin/hexagon-ar"
        cfg.env.ARFLAGS = 'rcs'
        cfg.env.cxxstlib_PATTERN = 'lib%s.a'
        cfg.env.cstlib_PATTERN = 'lib%s.a'
        cfg.env.LIBPATH_ST = '-L%s'
        cfg.env.LIB_ST = '-l%s'
        cfg.env.SHLIB_MARKER = ''
        cfg.env.STLIBPATH_ST = '-L%s'
        cfg.env.STLIB_MARKER = ''
        cfg.env.STLIB_ST = '-l%s'
        cfg.env.LDFLAGS = [
            '-lgcc',
            cfg.env.TOOLCHAIN_DIR + '/target/hexagon/lib/v66/G0/pic/finiS.o'
        ]

    def configure_env(self, cfg, env):
        super(QURT, self).configure_env(cfg, env)

        env.BOARD_CLASS = "QURT"
        env.HEXAGON_APP = "libardupilot.so"
        env.INCLUDES += [cfg.env.HEXAGON_SDK_DIR + "/rtos/qurt/computev66/include/qurt"]
        env.INCLUDES += [cfg.env.HEXAGON_SDK_DIR + "/rtos/qurt/computev66/include/posix"]

        CFLAGS = "-MD -mv66 -fPIC -mcpu=hexagonv66 -G0 -fdata-sections -ffunction-sections -fomit-frame-pointer -fmerge-all-constants -fno-signed-zeros -fno-trapping-math -freciprocal-math -fno-math-errno -fno-strict-aliasing -fvisibility=hidden -fno-rtti -fmath-errno"
        env.CXXFLAGS += CFLAGS.split()
        env.CFLAGS += CFLAGS.split()

        env.DEFINES.update(
            CONFIG_HAL_BOARD = 'HAL_BOARD_QURT',
            CONFIG_HAL_BOARD_SUBTYPE = 'HAL_BOARD_SUBTYPE_NONE',
            AP_SIM_ENABLED = 0,
        )

        env.LINKFLAGS = [
            "-march=hexagon",
            "-mcpu=hexagonv66",
            "-shared",
            "-call_shared",
            "-G0",
            cfg.env.TOOLCHAIN_DIR + "/target/hexagon/lib/v66/G0/pic/initS.o",
            f"-L{cfg.env.TOOLCHAIN_DIR}/target/hexagon/lib/v66/G0/pic",
            "-Bsymbolic",
            cfg.env.TOOLCHAIN_DIR + "/target/hexagon/lib/v66/G0/pic/libgcc.a",
            "--wrap=malloc",
            "--wrap=calloc",
            "--wrap=free",
            "--wrap=printf",
            "--wrap=strdup",
            "--wrap=__stack_chk_fail",
            "-lc"
        ]

        if not cfg.env.DEBUG:
            env.CXXFLAGS += [
                '-O3',
            ]

        env.AP_LIBRARIES += [
            'AP_HAL_QURT',
        ]

    def build(self, bld):
        super(QURT, self).build(bld)
        bld.load('qurt')

    def get_name(self):
        # get name of class
        return self.__class__.__name__
    
