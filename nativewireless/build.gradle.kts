import java.io.File
import javax.inject.Inject
import org.gradle.process.ExecOperations

plugins {
    alias(libs.plugins.android.library)
}

/**
 * Builds the Wi-Fi/Bluetooth decoders in rust/ (shared with the Windows app) into
 * librfa_wireless.so. Needs Rust with the Android target:
 *
 *     rustup target add aarch64-linux-android
 *
 * Only arm64-v8a: decoding 20 MS/s is beyond older phones anyway. Elsewhere the app hides the
 * WiFi and Bluetooth modes (NativeWireless.isAvailable).
 */
abstract class CargoBuild @Inject constructor(private val exec: ExecOperations) : DefaultTask() {
    @get:InputFiles @get:PathSensitive(PathSensitivity.RELATIVE)
    abstract val sources: ConfigurableFileCollection
    @get:Internal abstract val crateDir: DirectoryProperty
    @get:Internal abstract val targetDir: DirectoryProperty
    @get:Internal abstract val ndkDir: DirectoryProperty
    @get:OutputDirectory abstract val outputDir: DirectoryProperty

    @TaskAction
    fun build() {
        val windows = System.getProperty("os.name").startsWith("Windows")
        val exe = if (windows) ".exe" else ""
        // The NDK's clang itself, not its per-API-level .cmd wrappers: those break on long command lines.
        val clang = ndkDir.get().dir("toolchains/llvm/prebuilt").asFile.listFiles().orEmpty()
            .map { File(it, "bin/clang$exe") }.firstOrNull { it.exists() }
            ?: throw GradleException("No clang in the NDK at ${ndkDir.get()}")
        val home = File(System.getProperty("user.home"), ".cargo/bin/cargo$exe")
        val cargo = System.getenv("CARGO") ?: if (home.exists()) home.path else "cargo"
        val result = try {
            exec.exec {
                workingDir = crateDir.get().asFile
                commandLine(cargo, "build", "--release", "--locked", "--lib", "--target", TARGET, "--target-dir", targetDir.get().asFile.path)
                environment("CARGO_TARGET_AARCH64_LINUX_ANDROID_LINKER", clang.path)
                // API level = minSdk; 16 KB page sizes as in nativedab
                environment("CARGO_TARGET_AARCH64_LINUX_ANDROID_RUSTFLAGS", listOf(
                    "--target=aarch64-linux-android28", "-Wl,-z,max-page-size=16384", "-Wl,-z,common-page-size=16384",
                ).joinToString(" ") { "-Clink-arg=$it" })
                isIgnoreExitValue = true
            }
        } catch (e: Exception) {
            throw GradleException("The WiFi/Bluetooth decoders need Rust (https://rustup.rs), then: rustup target add $TARGET", e)
        }
        if (result.exitValue != 0) throw GradleException(
            "Building the WiFi/Bluetooth decoders failed, see above. If the target is missing: rustup target add $TARGET")
        File(targetDir.get().asFile, "$TARGET/release/librfa_wireless.so")
            .copyTo(File(outputDir.get().asFile, "arm64-v8a/librfa_wireless.so"), overwrite = true)
    }

    private companion object {
        const val TARGET = "aarch64-linux-android"
    }
}

android {
    namespace = "com.mantz_it.nativewireless"
    compileSdk {
        version = release(37)
    }
    defaultConfig {
        minSdk = 28
    }
    compileOptions {
        sourceCompatibility = JavaVersion.VERSION_11
        targetCompatibility = JavaVersion.VERSION_11
    }
}

val cargoBuild = tasks.register<CargoBuild>("cargoBuild") {
    description = "Builds librfa_wireless.so with cargo"
    crateDir = layout.projectDirectory.dir("rust")
    sources.from(fileTree("rust") { include("src/**", "Cargo.toml", "Cargo.lock") })
    targetDir = layout.buildDirectory.dir("cargo")
    ndkDir = androidComponents.sdkComponents.ndkDirectory
}

androidComponents {
    onVariants { variant ->
        variant.sources.jniLibs?.addGeneratedSourceDirectory(cargoBuild) { it.outputDir }
    }
}

dependencies {
    implementation(libs.androidx.annotation)
}
