// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

#pragma once

#include "recording.h"
#include "replay.h"

#include <stdbool.h>
#include <stdint.h>

typedef struct b3World b3World;

// Serialize the live world into buf, interning shape geometry into rec->registry.
// On success buf holds a self-contained snapshot image. Returns the byte count.
int b3SerializeWorld( b3World* world, b3RecBuffer* buf, b3Recording* rec );

// Returns the id written in the image for a geometry blob. A recording interns by content, a
// b3Snapshot by address.
typedef uint32_t b3InternGeometryFcn( void* context, b3GeometryKind kind, const void* data, int byteCount );

typedef struct b3SnapshotWriter
{
	b3InternGeometryFcn* internGeometry;
	void* context;

	// Keep the user data of live bodies, shapes and joints in the image, and restore it on load.
	bool keepUserData;
} b3SnapshotWriter;

// Like b3SerializeWorld, with the geometry ids and user data handled by the writer.
int b3SerializeWorldWith( b3World* world, b3RecBuffer* buf, const b3SnapshotWriter* writer );

// Overwrite a freshly-created (shell) world with the simulation state held in the
// snapshot image [data, size). Geometry references are resolved via the shared
// registry slots in rdr. Returns false on a corrupt or incompatible image.
bool b3DeserializeIntoShell( const uint8_t* data, int size, b3World* world, b3RecReader* rdr );
