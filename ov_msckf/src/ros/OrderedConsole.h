#ifndef OV_MSCKF_ORDERED_CONSOLE_H
#define OV_MSCKF_ORDERED_CONSOLE_H

#if defined(__linux__)
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>
#endif

namespace ov_msckf {
// Do not let an unread SSH terminal/pipe block the FIFO, its diagnostic writer,
// or the final join/printf. Ordinary files (e.g. a redirected audit log) retain
// their original semantics. Never F_SETFL an inherited descriptor: the shell
// can share its open file description. /proc gives this process its own one.
inline void configure_ordered_console() {
#if defined(__linux__)
  struct stat out{}, err{};
  if (fstat(STDOUT_FILENO, &out) != 0 || (!S_ISFIFO(out.st_mode) && !isatty(STDOUT_FILENO))) return;
  const bool common = fstat(STDERR_FILENO, &err) == 0 && out.st_dev == err.st_dev && out.st_ino == err.st_ino;
  const int fd = open("/proc/self/fd/1", O_WRONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd < 0) return;
  if (dup2(fd, STDOUT_FILENO) >= 0 && common) dup2(fd, STDERR_FILENO);
  close(fd);
#endif
}
} // namespace ov_msckf
#endif
