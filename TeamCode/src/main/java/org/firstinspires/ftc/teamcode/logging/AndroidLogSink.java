package org.firstinspires.ftc.teamcode.logging;

import android.content.ContentProviderClient;
import android.content.Context;
import android.os.Bundle;
import android.os.RemoteException;

import java.io.IOException;
import java.util.UUID;

/** 所有跨进程等待都发生在后台线程。使用 unstable client 避免记录进程异常拖垮 RC。 */
final class AndroidLogSink implements AsyncCsv.Sink {
    private final Context context;
    private final String mode;
    private String name;
    private ContentProviderClient client;

    AndroidLogSink(Context context, String mode) {
        this.context = context;
        this.mode = mode;
    }

    @Override public void open() throws IOException {
        name = System.currentTimeMillis() + "-" + mode + "-" + UUID.randomUUID().toString().substring(0, 8);
        client = context.getContentResolver().acquireUnstableContentProviderClient(
                context.getPackageName() + ".runlogs");
        if (client == null) throw new IOException("RunLogProvider unavailable");
    }

    @Override public void write(String csv, boolean first, boolean finish) throws RemoteException, IOException {
        Bundle data = new Bundle();
        data.putString("csv", csv);
        data.putBoolean("first", first);
        data.putBoolean("finish", finish);
        if (client.call("append", name, data) == null) throw new IOException("No log acknowledgement");
    }

    @Override public void close() {
        if (client != null) client.close();
    }
}
