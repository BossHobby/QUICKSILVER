# pylint: disable=missing-docstring,redefined-outer-name,unspecified-encoding

import os
import sys
import threading
from importlib.metadata import PackageNotFoundError, version

import certifi
import urllib3

Import("env")

try:
    # Dulwich 1.2.2 fixes hex SHA lookups in Git multi-pack indexes.
    dulwich_version = tuple(int(part) for part in version("dulwich").split(".")[:3])
    if dulwich_version < (1, 2, 2):
        raise ImportError("Dulwich 1.2.2 or newer is required")
except (PackageNotFoundError, ImportError):
    if env.Execute('$PYTHONEXE -m pip install "dulwich>=1.2.2"') != 0:
        raise RuntimeError("Failed to install Dulwich 1.2.2 or newer")

from dulwich import porcelain

system_flags = [s for s in env.GetProjectOption("system_flags", "").splitlines() if s]

common_flags = [
    "-Wdouble-promotion",
    "-fsingle-precision-constant",
    "-fno-strict-aliasing",
    "-fstack-usage",
    "-fno-stack-protector",
    "-fomit-frame-pointer",
    "-fno-unwind-tables",
    "-fno-asynchronous-unwind-tables",
    "-fno-math-errno",
    "-fmerge-all-constants",
]

c_flags = [
    "-std=gnu11",
]

cxx_flags = [
    "-std=gnu++20",
    "-fno-exceptions",
]

if env.GetBuildType() == "release":
    common_flags.insert(0, "-flto=auto")
    common_flags.insert(0, "-Ofast")

git_version = porcelain.describe(".")
if git_version[0] == "g":
    git_version = git_version[1:]
print("Git Version", git_version)

with open(os.path.join(env.subst("$PROJECT_DIR"), "VERSION"), "r") as version_file:
    firmware_version_string = version_file.read().strip()
print("Firmware Version", firmware_version_string)


def parse_firmware_version(version):
    if version.startswith("v"):
        version = version[1:]

    components = []
    for component in version.split("-", 1)[0].split(".")[:3]:
        if not component.isdigit():
            break
        components.append(min(int(component), 255))

    while len(components) < 3:
        components.append(0)

    return (components[0] << 16) | (components[1] << 8) | components[2]


firmware_version = parse_firmware_version(firmware_version_string)
print("Firmware Version ID", f"0x{firmware_version:06X}")
try:
    git_branch = porcelain.active_branch(".").decode("utf-8")
    if git_branch == "master":
        git_branch = ""
except:
    git_branch = "unknown"
    pass
print("Git Branch", git_branch)

targets_branch = os.environ.get("TARGETS_BRANCH")
if not targets_branch:
    targets_branch = "targets" if git_branch == "" else "targets-develop"
print("Targets Branch", targets_branch)

env.Append(
    GIT_VERSION=git_version,
    FIRMWARE_VERSION=firmware_version,
    GIT_BRANCH=git_branch,
    BUILD_UNFLAGS=["-Og", "-Os", "-DDEBUG"],
    ASFLAGS=system_flags + common_flags,
    CCFLAGS=system_flags + common_flags,
    CFLAGS=c_flags,
    CXXFLAGS=cxx_flags,
    CPPDEFINES=[("GIT_VERSION", git_version), ("FIRMWARE_VERSION", firmware_version)],
    LINKFLAGS=system_flags + common_flags + cxx_flags,
)


# Boards reuse the objects of the MCU build they extend. Every other environment
# keeps its own, so builds of different vehicles can run at the same time.
object_env = env.GetProjectOption("custom_base_env", env["PIOENV"])

# PlatformIO keeps one signature database for the whole project, which
# simultaneous builds overwrite. Store it beside the objects it describes.
env.SConsignFile(
    os.path.join("$PROJECT_BUILD_DIR", object_env, ".sconsign%d%d" % sys.version_info[:2])
)


def rewrite_source(localenv, node):
    dst = node.get_path()
    dst = dst.replace(localenv["PIOENV"], object_env)
    dst = os.path.splitext(dst)[0]
    return localenv.Object(source=node, target=dst)


env.AddBuildMiddleware(rewrite_source)


def touch(fname, times=None):
    with open(fname, "a"):
        os.utime(fname, times)


def try_lock(lock_file):
    # The OS releases the lock when the file closes or the process dies.
    try:
        if os.name == "nt":
            import msvcrt

            msvcrt.locking(lock_file.fileno(), msvcrt.LK_NBLCK, 1)
        else:
            import fcntl

            fcntl.flock(lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        return False
    return True


def update_targets():
    target_remote = "https://github.com/BossHobby/Targets.git"
    target_dir = os.path.join(env["PROJECT_DIR"], "targets")
    pool_manager = urllib3.PoolManager(ca_certs=certifi.where())

    if not os.path.exists(target_dir):
        porcelain.clone(
            target_remote,
            target=target_dir,
            branch=targets_branch,
            pool_manager=pool_manager,
        )
        touch(os.path.join(env["PROJECT_DIR"], "platformio.ini"))
    else:
        target_ref_before = porcelain.describe(target_dir)
        porcelain.pull(
            target_dir,
            target_remote,
            refspecs=f"+refs/heads/{targets_branch}:refs/heads/{targets_branch}",
            force=True,
            pool_manager=pool_manager,
        )
        porcelain.checkout(target_dir, targets_branch, force=True)
        target_ref_after = porcelain.describe(target_dir)

        if target_ref_before != target_ref_after:
            touch(os.path.join(env["PROJECT_DIR"], "platformio.ini"))


def fetch_thread():
    if os.environ.get("SKIP_TARGETS_CHECKOUT"):
        print("Skipping targets checkout")
        return

    with open(env.subst("$PROJECT_WORKSPACE_DIR/targets.lock"), "w") as lock_file:
        if not try_lock(lock_file):
            print("Skipping targets checkout, another build is updating it")
            return
        update_targets()


t = threading.Thread(target=fetch_thread)
t.start()
