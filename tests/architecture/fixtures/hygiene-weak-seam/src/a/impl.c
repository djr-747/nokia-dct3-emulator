int f(void) __attribute__((weak));
int f(void) {
    return 1;
}
int g(void) __attribute__((weak));
int g(void) {
    return 2;
}
