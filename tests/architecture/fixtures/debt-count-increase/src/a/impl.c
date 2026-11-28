int f(void) {
    const char *a = getenv("A");
    const char *b = getenv("B");
    const char *c = getenv("C");
    return (a ? 1 : 0) + (b ? 1 : 0) + (c ? 1 : 0);
}
