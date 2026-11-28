#pragma once
// Protecting a secret so that only the current operating-system user on this computer can
// read it back (DPAPI on Windows). Implementations: src/platform/windows/secrets.cpp and
// src/platform/posix/secrets.cpp.
#include <QByteArray>

namespace contour::platform {
// encrypt == true: `input` is the secret, `output` receives the protected bytes to store.
// encrypt == false: `input` is what was stored, `output` receives the secret.
// `description` labels the protected data for the operating system. Returns false, leaving
// `output` empty, if the operating system refuses.
bool protect_for_current_user(const QByteArray &input, bool encrypt, const wchar_t *description,
                              QByteArray &output);
} // namespace contour::platform
