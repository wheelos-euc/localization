// Copyright 2026 WheelOS. All Rights Reserved.
// Licensed under the Apache License, Version 2.0.

#include "modules/localization/global_alignment/scan2map/sha256.h"

#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <stdexcept>
#include <string>

extern char** environ;

namespace apollo::localization::scan2map {

std::string Sha256File(const std::string& path) {
  int descriptors[2];
  if (pipe(descriptors) != 0)
    throw std::runtime_error("cannot create hash pipe");
  posix_spawn_file_actions_t actions;
  if (posix_spawn_file_actions_init(&actions) != 0) {
    close(descriptors[0]);
    close(descriptors[1]);
    throw std::runtime_error("cannot initialize hash process");
  }
  int result =
      posix_spawn_file_actions_adddup2(&actions, descriptors[1], STDOUT_FILENO);
  if (!result)
    result = posix_spawn_file_actions_addclose(&actions, descriptors[0]);
  if (!result)
    result = posix_spawn_file_actions_addclose(&actions, descriptors[1]);
  std::string filename = path;
  char command[] = "sha256sum", option[] = "--";
  char* arguments[] = {command, option, filename.data(), nullptr};
  pid_t process = -1;
  if (!result)
    result =
        posix_spawnp(&process, command, &actions, nullptr, arguments, environ);
  posix_spawn_file_actions_destroy(&actions);
  close(descriptors[1]);
  if (result) {
    close(descriptors[0]);
    throw std::runtime_error("cannot start sha256sum: " +
                             std::to_string(result));
  }
  std::string digest;
  char buffer[128];
  ssize_t count = 0;
  for (;;) {
    count = read(descriptors[0], buffer, sizeof(buffer));
    if (count < 0 && errno == EINTR) continue;
    if (count <= 0) break;
    if (digest.size() < 64)
      digest.append(buffer, std::min<size_t>(count, 64 - digest.size()));
  }
  close(descriptors[0]);
  int status = 0;
  pid_t waited;
  do {
    waited = waitpid(process, &status, 0);
  } while (waited < 0 && errno == EINTR);
  if (count < 0 || waited != process || !WIFEXITED(status) ||
      WEXITSTATUS(status) != 0 || digest.size() != 64 ||
      digest.find_first_not_of("0123456789abcdef") != std::string::npos)
    throw std::runtime_error("SHA-256 verification failed");
  return digest;
}

}  // namespace apollo::localization::scan2map
