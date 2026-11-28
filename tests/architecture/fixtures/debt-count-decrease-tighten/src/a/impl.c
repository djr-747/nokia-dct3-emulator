int f(void) {
    const char *a = getenv("A");
    const char *b = getenv("B");
    return (a ? 1 : 0) + (b ? 1 : 0);
}
