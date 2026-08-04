-- User Account Table
CREATE TABLE players (
    player_id UUID PRIMARY KEY DEFAULT gen_random_uuid(),
    username VARCHAR(32) UNIQUE NOT NULL,
    created_at TIMESTAMP WITH TIME ZONE DEFAULT CURRENT_TIMESTAMP,
    mmr_rating INT DEFAULT 1200,
    xp_level INT DEFAULT 1
);

-- Player VR Metrics & Accessibility Profiles
CREATE TABLE player_vr_profiles (
    player_id UUID REFERENCES players(player_id) ON DELETE CASCADE,
    dominant_hand VARCHAR(5) CHECK (dominant_hand IN ('LEFT', 'RIGHT')),
    locomotion_type VARCHAR(10) CHECK (locomotion_type IN ('SMOOTH', 'TELEPORT')),
    vignette_enabled BOOLEAN DEFAULT FALSE,
    release_angle_offset FLOAT DEFAULT 0.0,
    PRIMARY KEY(player_id)
);

-- Match History State Log
CREATE TABLE match_records (
    match_id UUID PRIMARY KEY DEFAULT gen_random_uuid(),
    game_mode VARCHAR(10) CHECK (game_mode IN ('1v1', '2v2', '3v3', '5v5')),
    winning_team_id INT NOT NULL,
    duration_seconds INT NOT NULL,
    replay_blob_url TEXT,
    completed_at TIMESTAMP WITH TIME ZONE DEFAULT CURRENT_TIMESTAMP
);
