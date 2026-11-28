# Local changes

Upstream revision remains recorded in `QUICLY_COMMIT.txt`. Original copyright
and licence notices are retained.

- IPv6 address formatting passes the remaining buffer length to `inet_ntop`
  after writing the opening bracket. Passing the original length overruns
  the declared sub-buffer by one byte and aborts under fortified libc, even
  for a short address. Regression coverage in
  `tests/test_quic_address_format.py` compiles the actual helper with fortified
  libc and checks IPv4, IPv6, mapped IPv4 and maximum port formatting.
