package first.util.config.vars;

/**
 * Where a variable lives on the dashboard: a category (which config page)
 * and a name (which row). Ported from the FTChimera team's vars system.
 */
public class Section {
    /** Default dashboard category for named variables. */
    public static final String VARIABLES_CATEGORY = "Variables";
    /** Dashboard category available for modifier metadata. */
    public static final String MODIFIERS_CATEGORY = "Modifiers";

    /** The mutable dashboard category; no validation is performed. */
    public String category;
    /** The mutable dashboard row name; no validation is performed. */
    public String name;
    /** Whether this section describes a modifier rather than a variable. */
    public boolean isModifier;

    /**
     * Creates dashboard location metadata without registering anything.
     *
     * @param category the dashboard category, possibly null
     * @param name the dashboard row name, possibly null
     * @param isModifier whether the section represents a modifier
     */
    public Section(String category, String name, boolean isModifier) {
        this.category = category;
        this.name = name;
        this.isModifier = isModifier;
    }
}