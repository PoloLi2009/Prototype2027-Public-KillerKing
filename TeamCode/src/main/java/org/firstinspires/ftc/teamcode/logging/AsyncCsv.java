package org.firstinspires.ftc.teamcode.logging;

import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.TimeUnit;

/** 单一生产者为 OpMode。写盘卡住时丢样且计数，绝不让控制循环等待队列空间。 */
final class AsyncCsv {
    interface Sink extends AutoCloseable {
        void open() throws Exception;
        void write(String csv, boolean first, boolean finish) throws Exception;
    }

    private final ArrayBlockingQueue<LogRow> queue = new ArrayBlockingQueue<>(256);
    private volatile boolean closing;
    private volatile String failure;
    private volatile int saved;
    private int dropped;
    private LogRow last;

    AsyncCsv(Sink sink) {
        Thread writer = new Thread(() -> drain(sink), "RunLog-IPC");
        writer.setDaemon(true);
        writer.start();
    }

    void submit(LogRow row) {
        if (!queue.offer(row)) dropped++;
    }

    void finish(LogRow stop) {
        // STOP 单独保留，哪怕队列已满。此后不再提交任何样本。
        last = stop;
        closing = true;
    }

    int dropped() { return dropped; }
    boolean failed() { return failure != null; }
    String status() {
        if (failed()) return "失败 " + failure;
        return "已写 " + saved + " 行 / 丢 " + dropped + " 行";
    }

    private void drain(Sink sink) {
        try (Sink out = sink) {
            out.open();
            StringBuilder batch = new StringBuilder(16384);
            int rows = 0;
            while (true) {
                boolean done = closing && queue.isEmpty();
                LogRow row = done ? last : queue.poll(100, TimeUnit.MILLISECONDS);
                if (row != null) {
                    row.appendTo(batch);
                    rows++;
                }
                // 限制单次 Binder 消息大小。短局或低帧率下也及时刷新。
                if (done || row == null || rows >= 6 || batch.length() >= 24000) {
                    // 没有完整 STOP 帧（例如采样异常）时保留 .part。
                    boolean complete = done && last != null;
                    if (rows > 0 || (complete && saved > 0)) {
                        out.write(batch.toString(), saved == 0, complete);
                        saved += rows;
                        rows = 0;
                        batch.setLength(0);
                    }
                    if (done) return;
                }
            }
        } catch (Exception e) {
            failure = e.getClass().getSimpleName() + " " + e.getMessage();
            System.err.println("RunLog " + failure);
        }
    }
}
