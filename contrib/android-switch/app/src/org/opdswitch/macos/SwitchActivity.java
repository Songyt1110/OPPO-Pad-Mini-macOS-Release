// SPDX-License-Identifier: BSD-2-Clause-Patent
package org.opdswitch.macos;

import android.app.Activity;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.view.Gravity;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.TextView;

/** Three second countdown with a cancel button, then an orderly restart with the "go to macOS" marker. */
public class SwitchActivity extends Activity {
    private final Handler h = new Handler(Looper.getMainLooper());
    private TextView text;
    private int left = 3;

    @Override protected void onCreate(Bundle b) {
        super.onCreate(b);
        int p = (int) (24 * getResources().getDisplayMetrics().density);
        LinearLayout box = new LinearLayout(this);
        box.setOrientation(LinearLayout.VERTICAL); box.setPadding(p, p, p, p); box.setGravity(Gravity.CENTER);
        text = new TextView(this); text.setTextSize(20); text.setGravity(Gravity.CENTER); text.setPadding(0, 0, 0, p);
        Button cancel = new Button(this); cancel.setText("取消"); cancel.setOnClickListener(v -> finish());
        box.addView(text); box.addView(cancel); setContentView(box);
        tick();
    }
    private void tick() {
        if (left == 0) { text.setText("正在重启到 macOS…"); new Thread(this::restart).start(); return; }
        text.setText(left + " 秒后重启到 macOS"); left--; h.postDelayed(this::tick, 1000);
    }
    private void restart() {
        int rc = -1;
        try {
            rc = new ProcessBuilder("su", "-c", "[ \"$(id -u)\" = 0 ] || exit 9; sync; svc power reboot rtc || reboot rtc")
                    .redirectErrorStream(true).start().waitFor();
        } catch (Exception e) { /* no root: reported below */ }
        if (rc != 0) runOnUiThread(() -> text.setText("没有 root 权限。\n请打开 KernelSU →「超级用户」，允许「切到 macOS」。"));
    }
    @Override protected void onStop() { super.onStop(); h.removeCallbacksAndMessages(null); if (!isChangingConfigurations()) finish(); }
}
