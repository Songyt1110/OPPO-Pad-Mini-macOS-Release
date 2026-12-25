// SPDX-License-Identifier: BSD-2-Clause-Patent
package org.opdswitch.macos;

import android.app.PendingIntent;
import android.content.Intent;
import android.service.quicksettings.Tile;
import android.service.quicksettings.TileService;

/** Quick settings tile: opens the short countdown, which then restarts into macOS. */
public class SwitchTile extends TileService {
    @Override public void onStartListening() {
        Tile t = getQsTile();
        if (t != null) { t.setState(Tile.STATE_INACTIVE); t.updateTile(); }
    }
    @Override public void onClick() {
        Runnable go = () -> startActivityAndCollapse(PendingIntent.getActivity(this, 0,
                new Intent(this, SwitchActivity.class).addFlags(Intent.FLAG_ACTIVITY_NEW_TASK), PendingIntent.FLAG_IMMUTABLE));
        if (isLocked()) unlockAndRun(go); else go.run();
    }
}
