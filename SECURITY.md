# Reporting a security issue

Never upload handset/DSP/EEPROM images, private credentials, enrollment codes,
SMS journals, recordings or full private captures in a public issue. Describe
the model, backend, build/compiler and smallest reproducer first. Use private
vulnerability reporting when available; otherwise request a private contact
channel without publishing credentials or exploit details.

## Local data

Internet enrollment creates a private device identity. Give each simultaneous
client its own profile; sharing one credential across devices can invalidate
sessions. Profiles, databases, TLS credentials and captures belong outside Git.
Back up private NVRAM before experiments. Diagnostic captures can contain user
data even when the console output looks harmless.

Firmware is user-supplied data. Do not publish it as a binary, an archive,
encoded source array or a preloaded web artifact. Release-content CI is an
additional check, not a substitute for reviewing exported bytes and provenance.
