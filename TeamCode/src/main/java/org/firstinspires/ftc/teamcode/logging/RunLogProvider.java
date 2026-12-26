package org.firstinspires.ftc.teamcode.logging;

import android.content.ContentProvider;
import android.content.ContentValues;
import android.database.Cursor;
import android.net.Uri;
import android.os.Bundle;

import java.io.File;
import java.io.IOException;

/** 只接受同一个 App 的日志批次。文件系统操作全部在 :runlog 进程执行。 */
public final class RunLogProvider extends ContentProvider {
    @Override public boolean onCreate() {
        KillerKingApplication.logProcess = true;
        return true;
    }

    @Override public synchronized Bundle call(String method, String name, Bundle data) {
        if (!"append".equals(method) || data == null) throw new IllegalArgumentException("Invalid log request");
        File root = getContext().getExternalFilesDir(null);
        if (root == null) throw new IllegalStateException("No external storage");
        try {
            RunLogFiles.append(new File(root, "RunLogs"), name, data.getString("csv"),
                    data.getBoolean("first"), data.getBoolean("finish"));
            return Bundle.EMPTY;
        } catch (IOException failure) {
            throw new IllegalStateException("RunLogs: " + failure.getMessage());
        }
    }

    // 不提供数据库查询或任意路径读写。
    @Override public String getType(Uri uri) { return null; }
    @Override public Cursor query(Uri uri, String[] projection, String where, String[] args, String order) {
        throw new UnsupportedOperationException();
    }
    @Override public Uri insert(Uri uri, ContentValues values) { throw new UnsupportedOperationException(); }
    @Override public int update(Uri uri, ContentValues values, String where, String[] args) {
        throw new UnsupportedOperationException();
    }
    @Override public int delete(Uri uri, String where, String[] args) { throw new UnsupportedOperationException(); }
}
