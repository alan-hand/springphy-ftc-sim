package ftcsim.runner;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.OutputStream;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.jar.JarEntry;
import java.util.jar.JarOutputStream;
import java.util.stream.Collectors;
import java.util.zip.ZipEntry;
import java.util.zip.ZipOutputStream;

import javax.tools.JavaCompiler;
import javax.tools.ToolProvider;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

/**
 * A team's third-party libraries: read from the project's Gradle files, found with the libraries
 * they need in the repositories it lists (here a repository in a folder, so no network), kept in a
 * cache, and on TeamCode's classpath when it builds and runs.
 */
class TeamLibrariesTest {

    @TempDir
    Path tmp;

    private Path repo;
    private Path project;

    /** Publishes a library to the test repository: its classes compiled from {@code sources}, and its POM. */
    private void publish(String gav, String packaging, String dependenciesXml, Map<String, String> sources, List<String> leaveOut) throws Exception {
        String[] p = gav.split(":");
        Path dir = repo.resolve(p[0].replace('.', '/')).resolve(p[1]).resolve(p[2]);
        Files.createDirectories(dir);
        Files.writeString(dir.resolve(p[1] + "-" + p[2] + ".pom"), "<project><modelVersion>4.0.0</modelVersion><groupId>" + p[0]
                + "</groupId><artifactId>" + p[1] + "</artifactId><version>" + p[2] + "</version><packaging>" + packaging
                + "</packaging><dependencies>" + dependenciesXml + "</dependencies></project>");
        if (sources.isEmpty()) return;
        Path classes = compile(gav, sources);
        Path jar = tmp.resolve("jars").resolve(gav.replace(':', '_') + ".jar");
        Files.createDirectories(jar.getParent());
        try (JarOutputStream out = new JarOutputStream(Files.newOutputStream(jar))) {
            for (Path c : Files.walk(classes).filter(Files::isRegularFile).sorted().collect(Collectors.toList())) {
                String name = classes.relativize(c).toString().replace('\\', '/');
                if (leaveOut.stream().anyMatch(name::startsWith)) continue;
                out.putNextEntry(new JarEntry(name));
                out.write(Files.readAllBytes(c));
                out.closeEntry();
            }
        }
        if (packaging.equals("aar")) {
            try (ZipOutputStream out = new ZipOutputStream(Files.newOutputStream(dir.resolve(p[1] + "-" + p[2] + ".aar")))) {
                out.putNextEntry(new ZipEntry("AndroidManifest.xml"));
                out.write("<manifest/>".getBytes());
                out.putNextEntry(new ZipEntry("classes.jar"));
                out.write(Files.readAllBytes(jar));
                out.closeEntry();
            }
        } else {
            Files.copy(jar, dir.resolve(p[1] + "-" + p[2] + ".jar"));
        }
    }

    /** Compiles sources against the repository's jars so far. */
    private Path compile(String name, Map<String, String> sources) throws Exception {
        Path src = tmp.resolve("src").resolve(name.replace(':', '_'));
        Path out = tmp.resolve("classes").resolve(name.replace(':', '_'));
        Files.createDirectories(out);
        List<String> args = new ArrayList<>(List.of("--release", "8", "-Xlint:-options", "-d", out.toString()));
        Path jars = tmp.resolve("jars");
        if (Files.isDirectory(jars)) {
            args.add("-classpath");
            args.add(Files.list(jars).map(Path::toString).collect(Collectors.joining(java.io.File.pathSeparator)));
        }
        for (Map.Entry<String, String> e : sources.entrySet()) {
            Path f = src.resolve(e.getKey());
            Files.createDirectories(f.getParent());
            Files.writeString(f, e.getValue());
            args.add(f.toString());
        }
        JavaCompiler javac = ToolProvider.getSystemJavaCompiler();
        OutputStream err = new java.io.ByteArrayOutputStream();
        assertEquals(0, javac.run(null, null, err, args.toArray(new String[0])), err.toString());
        return out;
    }

    private static String dependency(String gav, String extra) {
        String[] p = gav.split(":");
        return "<dependency><groupId>" + p[0] + "</groupId><artifactId>" + p[1] + "</artifactId><version>" + p[2] + "</version>"
                + extra + "</dependency>";
    }

    private void project(String buildDependencies, Map<String, String> teamCode) throws Exception {
        project = tmp.resolve("FtcRobotController");
        Files.createDirectories(project.resolve("TeamCode/src/main/java"));
        Files.writeString(project.resolve("build.dependencies.gradle"), buildDependencies);
        Files.writeString(project.resolve("TeamCode/build.gradle"),
                "apply from: '../build.dependencies.gradle'\ndependencies {\n    implementation project(':FtcRobotController')\n}\n");
        for (Map.Entry<String, String> e : teamCode.entrySet()) {
            Path f = project.resolve("TeamCode/src/main/java").resolve(e.getKey());
            Files.createDirectories(f.getParent());
            Files.writeString(f, e.getValue());
        }
    }

    private TeamCodeCompiler.Result build(TeamLibraries libraries) throws Exception {
        TeamCodeCompiler compiler = new TeamCodeCompiler(List.of(new TeamCodeCompiler.SourceRoot(project.resolve("TeamCode/src/main/java"), false)),
                Files.createDirectories(tmp.resolve("out")), libraries);
        TeamCodeCompiler.Result r = compiler.compile();
        System.out.println(r.message());
        r.skipped().forEach(s -> System.out.println("  skipped " + s.file() + " - " + s.reason()));
        return r;
    }

    private static final String OP_MODE = "package org.firstinspires.ftc.teamcode;\n"
            + "import com.qualcomm.robotcore.eventloop.opmode.*;\n"
            + "@TeleOp(name = \"Drive\") public class Drive extends LinearOpMode {\n"
            + "    public static String go() { return new com.example.drive.Follower().plan(); }\n"
            + "    public void runOpMode() { }\n}\n";

    @Test
    void aProjectsLibrariesAreFoundWithTheLibrariesTheyNeedAndTeamCodeRunsWithThem() throws Exception {
        repo = Files.createDirectories(tmp.resolve("repo"));
        // Two versions of a math library: the follower asks for 1.5, another library for 2.0, and as
        // in Gradle the higher one wins. Only 2.0 has the method the follower calls.
        publish("com.example:math:2.0", "jar", "", Map.of("com/example/math/Vec.java",
                "package com.example.math; public class Vec { public static String length() { return \"math 2.0\"; } }"), List.of());
        // The follower is an Android library (an AAR), as many FTC libraries are, and its POM also
        // lists the FTC SDK (the simulator's own), an Android library, a test library and an
        // optional one, none of which is in this repository: none may be asked for.
        publish("com.example:drive:1.0", "aar",
                dependency("com.example:math:1.5", "")
                        + dependency("org.firstinspires.ftc:RobotCore:12.0.0", "")
                        + dependency("androidx.annotation:annotation:1.1.0", "")
                        + dependency("org.junit:junit:4.13", "<scope>test</scope>")
                        + dependency("com.example:extras:1.0", "<optional>true</optional>"),
                Map.of("com/example/drive/Follower.java",
                        "package com.example.drive; public class Follower { public String plan() { return com.example.math.Vec.length(); } }"),
                List.of());
        publish("com.example:logging:1.0", "pom", dependency("com.example:math:2.0", ""), Map.of(), List.of());
        publish("com.example:math:1.5", "jar", "", Map.of("com/example/math/Vec.java",
                "package com.example.math; public class Vec { }"), List.of());
        project("""
                repositories {
                    mavenCentral() // not asked: the test repository is first and has everything
                    maven { url '%s' }
                }
                buildscript { dependencies { classpath 'com.android.tools.build:gradle:8.7.0' } }
                dependencies {
                    implementation 'org.firstinspires.ftc:RobotCore:12.0.0'
                    implementation 'androidx.appcompat:appcompat:1.2.0'
                    implementation("com.example:drive:1.0")
                    implementation group: 'com.example', name: 'logging', version: '1.0'
                    /* implementation 'com.example:gone:1.0' */
                //    implementation 'com.example:gone:2.0'
                    testImplementation 'org.junit.jupiter:junit-jupiter:5.10.0'
                }
                """.formatted(repo.toUri()).replace("mavenCentral()", ""), Map.of("org/firstinspires/ftc/teamcode/Drive.java", OP_MODE));

        Path cache = tmp.resolve("cache");
        TeamLibraries libraries = new TeamLibraries(project, List.of(), cache);
        TeamCodeCompiler.Result r = build(libraries);
        TeamLibraries.Resolution libs = libraries.resolve();
        assertTrue(r.ok() && r.skipped().isEmpty(), r.message());
        assertEquals(List.of("com.example:drive:1.0", "com.example:logging:1.0", "com.example:math:2.0"),
                libs.used().stream().sorted().collect(Collectors.toList()));
        assertEquals(List.of(), libs.problems(), "nothing it shouldn't was asked for");
        assertEquals(List.of("androidx.annotation:annotation:1.1.0", "androidx.appcompat:appcompat:1.2.0"),
                libs.leftOut().stream().map(TeamLibraries.LeftOut::library).sorted().collect(Collectors.toList()),
                "the Android libraries are left out, and said; the FTC SDK is the simulator's");
        assertTrue(libs.leftOut().get(0).reason().contains("Android"), libs.leftOut().get(0).reason());
        assertTrue(r.message().contains("3 libraries, 2 left out"), r.message());

        Class<?> drive = Class.forName("org.firstinspires.ftc.teamcode.Drive", true, r.loader());
        assertEquals("math 2.0", drive.getMethod("go").invoke(null), "TeamCode runs with the AAR's classes and the highest math version");
        assertSame(OpMode.class, Class.forName(OpMode.class.getName(), false, r.loader()), "the SDK is the simulator's own");

        // The cache: with the repository gone, a new start finds every library where it left it.
        Files.walk(repo).sorted(java.util.Comparator.reverseOrder()).forEach(f -> f.toFile().delete());
        TeamLibraries again = new TeamLibraries(project, List.of(), cache);
        assertEquals(libs.used().stream().sorted().collect(Collectors.toList()), again.resolve().used().stream().sorted().collect(Collectors.toList()));
        assertEquals(List.of(), again.resolve().problems());
    }

    @Test
    void aLibraryClassThatNeedsAndroidSetsAsideOnlyTheFilesThatUseIt() throws Exception {
        repo = Files.createDirectories(tmp.resolve("repo"));
        // A library with a class that needs a part of Android the simulator doesn't have (compiled
        // against a stand-in of it, which isn't published), one that uses that class, and one that
        // doesn't. As on the JVM, only the classes that need it can't run.
        publish("com.example:tuning:1.0", "jar", "", Map.of(
                "android/widget/TextView.java", "package android.widget; public class TextView { }",
                "com/example/tuning/Screen.java", "package com.example.tuning; public class Screen { Object v = new android.widget.TextView(); }",
                "com/example/tuning/Tuner.java", "package com.example.tuning; public class Tuner { public Tuner() { new Screen(); } }",
                "com/example/tuning/Gains.java", "package com.example.tuning; public class Gains { public static double kP() { return 0.1; } }"),
                List.of("android/"));
        project("repositories { maven { url = uri(\"" + repo.toUri() + "\") } }\n"
                        + "dependencies { implementation(\"com.example:tuning:1.0\") }\n",
                Map.of("org/firstinspires/ftc/teamcode/Drive.java", "package org.firstinspires.ftc.teamcode;\n"
                                + "import com.qualcomm.robotcore.eventloop.opmode.*;\n"
                                + "@TeleOp public class Drive extends OpMode { double k = com.example.tuning.Gains.kP();\n"
                                + "    public void init() { } public void loop() { } }\n",
                        "org/firstinspires/ftc/teamcode/TuneIt.java", "package org.firstinspires.ftc.teamcode;\n"
                                + "import com.example.tuning.Tuner;\n"
                                + "public class TuneIt { public static Tuner tuner() { return new Tuner(); } }\n",
                        "org/firstinspires/ftc/teamcode/TuneOpMode.java", "package org.firstinspires.ftc.teamcode;\n"
                                + "import com.qualcomm.robotcore.eventloop.opmode.*;\n"
                                + "@TeleOp public class TuneOpMode extends OpMode { public void init() { TuneIt.tuner(); } public void loop() { } }\n"));

        TeamCodeCompiler.Result r = build(new TeamLibraries(project, List.of(), tmp.resolve("cache")));
        assertTrue(r.ok(), r.message());
        assertEquals(List.of("Drive"), r.opModes().stream().map(OpModeInfo::name).collect(Collectors.toList()));
        assertEquals(2, r.skipped().size(), r.skipped().toString());
        TeamCodeCompiler.Skipped tuneIt = r.skipped().stream().filter(s -> s.file().endsWith("TuneIt.java")).findFirst().orElseThrow();
        assertTrue(tuneIt.reason().contains("com.example.tuning.Tuner (com.example:tuning:1.0)")
                && tuneIt.reason().contains("android.widget.TextView"), tuneIt.reason());
        assertTrue(r.skipped().stream().anyMatch(s -> s.file().endsWith("TuneOpMode.java")), "the file that uses it is set aside in turn");
    }

    @Test
    void theTeamsVersionOfALibraryTheSimulatorAlsoUsesIsTheOneTeamCodeRunsWith() throws Exception {
        repo = Files.createDirectories(tmp.resolve("repo"));
        // The simulator's web server brings its own Kotlin standard library; a team's libraries
        // can be built against a newer one, whose additions the simulator's doesn't have.
        publish("org.jetbrains.kotlin:kotlin-stdlib:99.0.0", "jar", "", Map.of("kotlin/KotlinVersion.java",
                "package kotlin; public final class KotlinVersion { public static String fromTheTeamsBuild() { return \"99.0.0\"; } }"), List.of());
        assertTrue(OpMode.class.getClassLoader().getResource("kotlin/KotlinVersion.class") != null, "the simulator has a Kotlin of its own");
        project("repositories { maven { url '" + repo.toUri() + "' } }\ndependencies { implementation 'org.jetbrains.kotlin:kotlin-stdlib:99.0.0' }\n",
                Map.of("org/firstinspires/ftc/teamcode/K.java", "package org.firstinspires.ftc.teamcode;\n"
                        + "public class K { public static String version() { return kotlin.KotlinVersion.fromTheTeamsBuild(); } }\n"));
        TeamCodeCompiler.Result r = build(new TeamLibraries(project, List.of(), tmp.resolve("cache")));
        assertTrue(r.ok() && r.skipped().isEmpty(), r.message());
        assertEquals("99.0.0", Class.forName("org.firstinspires.ftc.teamcode.K", true, r.loader()).getMethod("version").invoke(null));
        Class<?> k = Class.forName("kotlin.KotlinVersion", false, ((TeamCodeClassLoader) r.loader()).fresh());
        assertTrue(k.getProtectionDomain().getCodeSource().getLocation().toString().contains("99.0.0"), "a fresh TeamCode loader too");
    }

    @Test
    void libsAddsJarsAarsAndFoldersOfThem() throws Exception {
        repo = Files.createDirectories(tmp.resolve("repo"));
        publish("com.example:math:2.0", "jar", "", Map.of("com/example/math/Vec.java",
                "package com.example.math; public class Vec { public static String length() { return \"math 2.0\"; } }"), List.of());
        publish("com.example:drive:1.0", "aar", dependency("com.example:math:2.0", ""), Map.of("com/example/drive/Follower.java",
                "package com.example.drive; public class Follower { public String plan() { return com.example.math.Vec.length(); } }"), List.of());
        Path folder = Files.createDirectories(tmp.resolve("libs"));
        Files.copy(repo.resolve("com/example/math/2.0/math-2.0.jar"), folder.resolve("math-2.0.jar"));
        project("", Map.of("org/firstinspires/ftc/teamcode/Drive.java", OP_MODE));
        Files.delete(project.resolve("build.dependencies.gradle"));
        TeamCodeCompiler.Result r = build(new TeamLibraries(project, List.of(repo.resolve("com/example/drive/1.0/drive-1.0.aar"), folder),
                tmp.resolve("cache")));
        assertTrue(r.ok() && r.skipped().isEmpty(), r.message());
        assertEquals("math 2.0", Class.forName("org.firstinspires.ftc.teamcode.Drive", true, r.loader()).getMethod("go").invoke(null));
        assertFalse(Files.exists(repo.resolve("com/example/drive/1.0/drive-1.0-aar")), "the AAR is unpacked in the cache, not beside it");
    }

    @Test
    void gradleFilesAreReadAsTheRobotsBuildReadsThem() throws Exception {
        Path dir = Files.createDirectories(tmp.resolve("p/TeamCode"));
        Files.writeString(tmp.resolve("p/build.dependencies.gradle.kts"), """
                repositories {
                    mavenCentral()
                    google()
                    maven("https://repo.dairy.foundation/releases") // a comment with a 'quote
                    maven { url = uri("https://maven.brott.dev/") }
                }
                dependencies {
                    implementation("com.pedropathing:revhub:3.0.2")
                    api("org.example:api-lib:1.0@aar")
                    compileOnly("org.example:annotations:1.0")
                    runtimeOnly("org.example:runtime:2.0")
                    implementation(platform("org.example:bom:1.0"))
                    androidTestImplementation("org.example:never:1.0")
                    annotationProcessor("org.example:never:1.0")
                }
                """);
        Files.writeString(dir.resolve("build.gradle"), """
                apply plugin: 'com.android.application'
                dependencies {
                    implementation project(':FtcRobotController')
                    implementation fileTree(dir: 'libs', include: ['*.jar'])
                }
                """);
        TeamLibraries.GradleDependencies g = TeamLibraries.GradleDependencies.read(
                new TeamLibraries(tmp.resolve("p"), List.of(), tmp.resolve("cache")).gradleFiles());
        assertEquals(List.of(TeamLibraries.MAVEN_CENTRAL, TeamLibraries.GOOGLE, "https://repo.dairy.foundation/releases/",
                "https://maven.brott.dev/"), g.repositories());
        assertEquals(List.of("com.pedropathing:revhub:3.0.2", "org.example:api-lib:1.0", "org.example:annotations:1.0",
                "org.example:runtime:2.0"), g.dependencies());
        assertEquals(1, g.problems().size(), g.problems().toString());
        assertTrue(g.problems().get(0).contains("platform(\"org.example:bom:1.0\")") && g.problems().get(0).contains("libs="), g.problems().get(0));
    }

    @Test
    void versionsAreOrderedAsGradleOrdersThem() {
        String[] ascending = {"1.0-SNAPSHOT", "1.0-alpha1", "1.0-beta2", "1.0-rc1", "1.0", "1.0.1", "1.2", "1.10", "2.0", "2.3.21", "2.4.10"};
        for (int i = 0; i + 1 < ascending.length; i++) {
            assertTrue(MavenResolver.compareVersions(ascending[i], ascending[i + 1]) < 0, ascending[i] + " < " + ascending[i + 1]);
            assertTrue(MavenResolver.compareVersions(ascending[i + 1], ascending[i]) > 0, ascending[i + 1] + " > " + ascending[i]);
        }
        assertEquals(0, MavenResolver.compareVersions("1.0", "1.0.0"));
    }
}
