package org.firstinspires.ftc.teamcode.logging;

/** 控制循环只复制基本数值和不可变字符串，后台再把它们转成 CSV。 */
public final class LogRow {
    private final double[] numbers = new double[160];
    private final String[] text = new String[numbers.length];
    private final StringBuilder header;
    private int count;

    LogRow(boolean first) {
        header = first ? new StringBuilder() : null;
    }

    private int column(String name) {
        if (header != null) {
            if (count > 0) header.append(',');
            header.append(name);
        }
        return count++;
    }

    public void put(String key, double value) { numbers[column(key)] = value; }
    public void put(String key, boolean value) { put(key, value ? 1 : 0); }
    public void put(String key, String value) { text[column(key)] = value == null ? "" : value; }

    void appendTo(StringBuilder out) {
        if (header != null) out.append(header).append('\n');
        for (int i = 0; i < count; i++) {
            if (i > 0) out.append(',');
            if (text[i] != null) {
                out.append('"').append(text[i].replace("\"", "\"\"")).append('"');
            } else if (Double.isFinite(numbers[i])) {
                double value = numbers[i];
                if ((long) value == value) out.append((long) value);
                else out.append(value);
            }
        }
        out.append('\n');
    }
}
