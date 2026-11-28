int helper(void);
int f(void) {
    extern int helper(void);
    return helper();
}
int g(void) {
    extern int helper(void);
    return helper() + 1;
}
