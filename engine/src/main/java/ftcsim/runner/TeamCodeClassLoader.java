package ftcsim.runner;

import java.io.IOException;
import java.net.URL;
import java.net.URLClassLoader;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Enumeration;
import java.util.List;

/**
 * Loads one robot's TeamCode and its libraries. The FTC SDK, Android's stand-ins and Java come from
 * the simulator, shared with it as on the robot. Every other class is the team's own first: a
 * library TeamCode was built with (say a newer Kotlin standard library than the one the
 * simulator's web server uses) runs with the version the team's build chose, as on the robot,
 * where the app has only the team's.
 */
public final class TeamCodeClassLoader extends URLClassLoader {
    static {
        registerAsParallelCapable();
    }

    /** Packages that are the simulator's: always loaded from it, so TeamCode and the simulator share them. */
    private static final List<String> SHARED = List.of("java.", "javax.", "jdk.", "sun.", "com.sun.", "org.w3c.", "org.xml.",
            "android.", "com.qualcomm.", "org.firstinspires.", "org.opencv.", "org.openftc.", "ftcsim.");

    public TeamCodeClassLoader(URL[] urls, ClassLoader parent) {
        super(urls, parent);
    }

    /** A new loader of the same classes, for a fresh start of TeamCode's static fields. */
    public TeamCodeClassLoader fresh() {
        return new TeamCodeClassLoader(getURLs(), getParent());
    }

    private static boolean shared(String name) {
        for (String p : SHARED) if (name.startsWith(p)) return true;
        return false;
    }

    @Override
    protected Class<?> loadClass(String name, boolean resolve) throws ClassNotFoundException {
        if (shared(name)) return super.loadClass(name, resolve);
        synchronized (getClassLoadingLock(name)) {
            Class<?> c = findLoadedClass(name);
            if (c == null) {
                try {
                    c = findClass(name);
                } catch (ClassNotFoundException e) {
                    c = getParent().loadClass(name);
                }
            }
            if (resolve) resolveClass(c);
            return c;
        }
    }

    @Override
    public URL getResource(String name) {
        if (shared(name.replace('/', '.'))) return super.getResource(name);
        URL own = findResource(name);
        return own != null ? own : getParent().getResource(name);
    }

    @Override
    public Enumeration<URL> getResources(String name) throws IOException {
        if (shared(name.replace('/', '.'))) return super.getResources(name);
        List<URL> out = new ArrayList<>(Collections.list(findResources(name)));
        out.addAll(Collections.list(getParent().getResources(name)));
        return Collections.enumeration(out);
    }
}
