# FTCUtils Java configuration port

The Java configuration API and seven variable test classes originate from
[FTCUtils by shlok-k720](https://github.com/shlok-k720/FTCUtils), under
`core/src/main/java/com/rmsftc/utils/config` and
`core/src/test/java/com/rmsftc/utils/config/vars`.
The upstream full Apache License 2.0 is included in [LICENSE](LICENSE).

The imported Java code has package renaming only: `com.rmsftc.utils` becomes
`first.util`. The Kotlin `Types.kt` file is deliberately omitted; this is a
Java-only port. `ConfigurationTest` is additional local contract coverage.

`defaults()` is public, as required by `IConfiguration`; implementations must
not reduce its visibility. `Configuration` invokes `defaults()` and the
configurator during superclass construction, before subclass field initializers
and constructor bodies run. Do not rely on subclass-initialized fields there;
later field initializers can overwrite defaults or configured values. Initialize
configuration fields in `defaults()` instead. Calling `config(...)` resets
defaults before applying the configurator and returns the same instance.