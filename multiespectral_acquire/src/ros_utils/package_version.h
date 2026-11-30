/**
 * @file    package_version.h
 * @brief   Start-up version line of a C++ node, the counterpart of
 *          multiespectral_acquire.version_info.version_line():
 *            "<package> <version> (<git describe>[-dirty], <branch>)"
 *          The version is that of the package.xml at the path ROS resolves the
 *          package to now (symlinks resolved), the git state that of the
 *          checkout containing it. Never throws; what cannot be determined is
 *          reported as such ("no git checkout", "git state unknown", ...).
 */

#ifndef PACKAGE_VERSION_H
#define PACKAGE_VERSION_H

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

#include <pwd.h>
#include <sys/stat.h>
#include <unistd.h>

#include <ros/package.h>

namespace package_version {

/** Run a shell command: true on exit code 0; out = stdout without trailing newlines */
inline bool run(const std::string& cmd, std::string& out)
{
    out.clear();
    FILE* pipe = popen(cmd.c_str(), "r");
    if (!pipe) return false;
    char buf[256];
    while (fgets(buf, sizeof(buf), pipe)) out += buf;
    while (!out.empty() && (out.back() == '\n' || out.back() == '\r')) out.pop_back();
    return pclose(pipe) == 0;
}

/** Single-quoted shell argument */
inline std::string quote(const std::string& s)
{
    std::string q = "'";
    for (char c : s) q += (c == '\'') ? std::string("'\\''") : std::string(1, c);
    return q + "'";
}

/** <version> of a package.xml, empty if there is none */
inline std::string manifestVersion(const std::string& package_xml)
{
    std::ifstream f(package_xml);
    const std::string text((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    const auto tag = text.find("<version");
    const auto start = tag == std::string::npos ? tag : text.find('>', tag);
    const auto end = start == std::string::npos ? start : text.find("</version>", start);
    if (end == std::string::npos) return "";
    const std::string v = text.substr(start + 1, end - start - 1);
    const auto b = v.find_first_not_of(" \t\r\n");
    return b == std::string::npos ? "" : v.substr(b, v.find_last_not_of(" \t\r\n") - b + 1);
}

/** Top folder of the git checkout containing path (it holds .git), empty if none */
inline std::string repoRoot(std::filesystem::path p)
{
    std::error_code ec;
    for (; !p.empty(); p = p.parent_path()) {
        if (std::filesystem::exists(p / ".git", ec)) return p.string();
        if (p == p.root_path()) break;
    }
    return "";
}

/** The start-up version line of `package` (see the file comment) */
inline std::string versionLine(const std::string& package)
{
    try {
        std::string path = ros::package::getPath(package);
        if (path.empty()) return package + " (package not found)";
        std::error_code ec;
        const auto real = std::filesystem::canonical(path, ec);
        if (!ec) path = real.string();
        const std::string version = manifestVersion(path + "/package.xml");
        const std::string text = package + (version.empty() ? "" : " " + version);
        const std::string root = repoRoot(path);
        if (root.empty()) return text + " (no git checkout)";

        // As root (capture services) git runs as the owner of the checkout, it
        // refuses "dubious ownership" repos otherwise. Neither status (with
        // GIT_OPTIONAL_LOCKS=0) nor describe without --dirty writes into the repo.
        std::string git = "GIT_OPTIONAL_LOCKS=0 LC_ALL=C ";
        struct stat st;
        if (geteuid() == 0 && stat(root.c_str(), &st) == 0 && st.st_uid != 0 &&
            access("/usr/sbin/runuser", X_OK) == 0) {
            if (const passwd* pw = getpwuid(st.st_uid)) git += "/usr/sbin/runuser -u " + quote(pw->pw_name) + " -- ";
        }
        git += "git -c safe.directory=" + quote(root) + " -C " + quote(root) + " ";

        std::string describe, status, branch;
        if (!run(git + "describe --tags --always 2>/dev/null", describe) || describe.empty())
            return text + " (git state unknown)";
        if (!run(git + "status --porcelain --untracked-files=no 2>/dev/null", status)) describe += ", dirty unknown";
        else if (!status.empty()) describe += "-dirty";
        if (!run(git + "rev-parse --abbrev-ref HEAD 2>/dev/null", branch)) branch = "branch unknown";
        else if (branch == "HEAD") branch = "detached";
        return text + " (" + describe + ", " + branch + ")";
    } catch (const std::exception& e) {
        return package + " (version unknown: " + e.what() + ")";
    }
}

}  // namespace package_version

#endif  // PACKAGE_VERSION_H
