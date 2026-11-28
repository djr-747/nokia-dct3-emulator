/* Localhost TLS test credentials, shared by the QUIC tests.
 *
 * Test-only, committed.  Generated once with:
 * openssl req -x509 -newkey rsa:2048 -days 3650
 * -subj "/CN=localhost" -addext "subjectAltName=DNS:localhost,IP:127.0.0.1"
 */
#ifndef TEST_LOCALHOST_PEM_H
#define TEST_LOCALHOST_PEM_H

static const char tq_cert_pem[] =
    "-----BEGIN CERTIFICATE-----\n"
    "MIIDJTCCAg2gAwIBAgIUbbjNLFW5Oz+YTHM4efqv1Lo0TF0wDQYJKoZIhvcNAQEL\n"
    "BQAwFDESMBAGA1UEAwwJbG9jYWxob3N0MB4XDTI2MTEyMjIzNTI1NloXDTM2MTEx\n"
    "OTIzNTI1NlowFDESMBAGA1UEAwwJbG9jYWxob3N0MIIBIjANBgkqhkiG9w0BAQEF\n"
    "AAOCAQ8AMIIBCgKCAQEA4vOAfjpOHBg6Eajc6lo341Y+emi5X6/qLRWz2mo2iHi9\n"
    "Ef29ZQ9PobjvVaRdv0SeNG21q0v6U3Q+N3Q4d2+Q5g/yV8iljDHHH1K+qm6SjE2u\n"
    "9d3n8HKp22UABkLzGUHH6gTsvDDXkUAdwm4EX+XBBHgtSTl6zEV+wUbUveOANEKh\n"
    "s22TvUZlTA7gB0+iysxELfqWpfNcfoMs3HyzqmIVxQs7gjtmD6p4XZDgNLtlrbO+\n"
    "AaBP8nkyqQrQ8dKk5LfydpfeG2WTIGiNJuxn6MvIgz1l4M1ychp/0+1ZI7ib/WSt\n"
    "On+i5/U/C0Keq6L5nNiZRcLSV6rK9fr52UZyIfRzHwIDAQABo28wbTAdBgNVHQ4E\n"
    "FgQUJB3/3+IggSkHjGGlQO00ywzJ32swHwYDVR0jBBgwFoAUJB3/3+IggSkHjGGl\n"
    "QO00ywzJ32swDwYDVR0TAQH/BAUwAwEB/zAaBgNVHREEEzARgglsb2NhbGhvc3SH\n"
    "BH8AAAEwDQYJKoZIhvcNAQELBQADggEBAGhIsOSXyorbNtpUiamGsEHWJjjjgOCU\n"
    "U9/ZT283s30itUJMsTCT18A2SwvGCkzqsR/N8TGmgZOWfCtKMFKK3yVvg/oYYi9H\n"
    "iHX7OEno7OZbqqNOJtG+uFNd/yhbtX/VaqhHIOPnlcpbcPoSoIDbZTMIZY7XtKH0\n"
    "kPVxKWvaZNH2A3QDDooEVthKUhA1qrtmCteX3zKGMbHVNhW5kQbmy9qd7JqZ0n7+\n"
    "4CDS5wPm5KPq1KhkkrPl+hCq1xucbow1yam+n8NdkbDUdeghOdn/ndrXiolXa10B\n"
    "pGHaZsntgt4Q8FinMQXkv3A21pdhi6I8V5oUvzFChr7VtSryhtblAiI=\n"
    "-----END CERTIFICATE-----\n";
static const char tq_key_pem[] =
    "-----BEGIN PRIVATE KEY-----\n"
    "MIIEvQIBADANBgkqhkiG9w0BAQEFAASCBKcwggSjAgEAAoIBAQDi84B+Ok4cGDoR\n"
    "qNzqWjfjVj56aLlfr+otFbPaajaIeL0R/b1lD0+huO9VpF2/RJ40bbWrS/pTdD43\n"
    "dDh3b5DmD/JXyKWMMccfUr6qbpKMTa713efwcqnbZQAGQvMZQcfqBOy8MNeRQB3C\n"
    "bgRf5cEEeC1JOXrMRX7BRtS944A0QqGzbZO9RmVMDuAHT6LKzEQt+pal81x+gyzc\n"
    "fLOqYhXFCzuCO2YPqnhdkOA0u2Wts74BoE/yeTKpCtDx0qTkt/J2l94bZZMgaI0m\n"
    "7Gfoy8iDPWXgzXJyGn/T7VkjuJv9ZK06f6Ln9T8LQp6rovmc2JlFwtJXqsr1+vnZ\n"
    "RnIh9HMfAgMBAAECggEANnMca2x6rAPl/rGoWvONQBZDhCPXAc2XXfy8e1ULQ1/Q\n"
    "YN4jT/lF7jOL/Fykf0yrtkFyGihu5RHZEX3pREJ4nbHKv2Psz/9rWikEhKhlsZK7\n"
    "vNJiIM6p0PDg+h+a6n7dQ1iuIZKITZl36ltx4j4hunxIxS4st5Ce0ik3xl0sN50n\n"
    "DZ5x9NDkwU9Nf0TaLz3sbesubq5j3/yxzBenjoot1vpQQBEIRdm8OE0ne/xDy1YI\n"
    "PRxqXj6npDWTk+v+jKamDXP34KUP3K7P5Stk0b+DVzT4LuMvbfmJ9pZIRzRXB0Sb\n"
    "Aut6FuxH1kbE8IeF5ld49m/Ugi7kpb+hm86etWHVFQKBgQD++NLrYY5EE797exuG\n"
    "re2AqBTPiHi+UKa3xAa9c5UfF4kMqYOyOQm/l0e94oZ6LJ+WpORWIwOkkgoHc7hm\n"
    "z5ESnqlRVnww8hyHeNWEHqx3awUdqwj1A2PMg3vLTAwdCz7vRujPRPpPoorfRY1Q\n"
    "s6QDxdPyKE1UX+/iu49RlupDKwKBgQDj3cFwSgYbsoA1GkTfSs5oBjvNhBZGYkci\n"
    "6zlLhGCjM18ToEYNlUpjgiqgVBVJ8U8ZZg2HjaZJeWmHTxKXOpZuVAMCmoxsytTP\n"
    "DFh80urAPm9v3ZkUJX0fVsoPzwSyRWh7nu81vdrOzgCcgtaN7UL0mcRRL4NioYiO\n"
    "inaFvWnl3QKBgFUgzIMMIky2bzMSCkGwJmDTPYeA4BdipBcs2rc8NOiZmgdhPXgu\n"
    "tQODxc8vJ4j5Bxtr2FSuAhRbMgAE8edZm+0kjhF7F6Hb5AyTGm6vMxP35lBef3IW\n"
    "fKaWq6lXrZ+w1oVbHnW9aPlXopgjB6iPIc6kqTvrms317gi8aIBsK7DbAoGAfDWJ\n"
    "GDiBk999W3TyTfVtBe8/8gsqSTuRI0utc6i5NLzv+rbG+OiEIDH4ImUzJZdQUrv6\n"
    "bAWeuzZfe85yh9T74zAQY/7yxOrbjfFg2snuBNUD0aqtovm8drTMeEmUeciz547/\n"
    "PgA7obdRRf9cDQlkEgkvpkGMENuUoH6BlO1nKFECgYEAoTQwO8ZCazH3ls7Uf3pp\n"
    "gZnV1wreEW2BCQnA9jngxUhhgBJRmgQifM12PRPYaItGGe2rrwyxyyHI/Nfijb3u\n"
    "ibEDN6pAclkxkmi0lE+Q9lHB4bojD+LGDIycknWgwMLSnKECMz7lLzp6d6fy3frB\n"
    "Fsc8aUhhCFStqm12Wl5XJhw=\n"
    "-----END PRIVATE KEY-----\n";
#endif /* TEST_LOCALHOST_PEM_H */
