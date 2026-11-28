"""Exercise the vendored address formatter with libc buffer checks enabled."""
import os
from pathlib import Path
import shlex
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


class QuicAddressFormatTests(unittest.TestCase):
    def test_ipv4_and_ipv6_with_fortified_exact_size_buffer(self):
        source = (ROOT/'third_party/quicly/lib/quicly.c').read_text()
        # Compile the actual dependency helper, not a reimplementation. The
        # surrounding QUIC engine is not needed to reproduce its libc contract.
        start = source.index('#define LONGEST_ADDRESS_STR')
        end = source.index('\nstatic int new_path(', start)
        helper = source[start:end]
        program = '''#include <arpa/inet.h>
#include <assert.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
'''+helper+'''
int main(void) {
    const struct { int family; const char *input; const char *expected; unsigned port; } cases[] = {
        {AF_INET, "127.0.0.1", "127.0.0.1:0", 0},
        {AF_INET, "255.255.255.255", "255.255.255.255:65535", 65535},
        {AF_INET6, "2001:db8::1", "[2001:db8::1]:65535", 65535},
        {AF_INET6, "ffff:ffff:ffff:ffff:ffff:ffff:ffff:ffff",
         "[ffff:ffff:ffff:ffff:ffff:ffff:ffff:ffff]:65535", 65535},
        {AF_INET6, "::ffff:192.0.2.1", "[::ffff:192.0.2.1]:44399", 44399},
        {AF_INET6, "::1", "[::1]:0", 0}
    };
    for (unsigned i = 0; i < sizeof(cases)/sizeof(cases[0]); ++i) {
        char output[sizeof(LONGEST_ADDRESS_STR)];
        struct sockaddr_storage address = {0};
        address.ss_family = cases[i].family;
        if (cases[i].family == AF_INET) {
            struct sockaddr_in *v4 = (struct sockaddr_in *)&address;
            v4->sin_port = htons(cases[i].port);
            assert(inet_pton(AF_INET, cases[i].input, &v4->sin_addr) == 1);
        } else {
            struct sockaddr_in6 *v6 = (struct sockaddr_in6 *)&address;
            v6->sin6_port = htons(cases[i].port);
            assert(inet_pton(AF_INET6, cases[i].input, &v6->sin6_addr) == 1);
        }
        stringify_address(output, (struct sockaddr *)&address);
        assert(strcmp(output, cases[i].expected) == 0);
    }
    puts("address formatting PASS: 6 cases");
}
'''
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            (path/'test.c').write_text(program)
            compiler = shlex.split(os.environ.get('CC', 'cc'))
            subprocess.run([*compiler, '-std=gnu11', '-O2', '-D_FORTIFY_SOURCE=2',
                '-Wall', '-Wextra', '-Werror', str(path/'test.c'), '-o', str(path/'test')],
                check=True, timeout=30)
            result = subprocess.run([str(path/'test')], capture_output=True, text=True,
                                    check=True, timeout=5)
            self.assertIn('6 cases', result.stdout)


if __name__ == '__main__':
    unittest.main()
