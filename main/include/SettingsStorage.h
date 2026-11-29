#pragma once

// Load configuration before starting tasks that use settings or workers.
void loadSettings();
void maybeSaveSettings();
void saveSettingsNow();
bool resetStoredSettings();
