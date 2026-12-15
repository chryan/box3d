// SPDX-FileCopyrightText: 2026 Ryan Chew
// SPDX-License-Identifier: MIT

#include "core.h"
#include "physics_world.h"
#include "recording.h"
#include "replay.h"
#include "world_snapshot.h"

#include "box3d/box3d.h"

#include <stdint.h>
#include <string.h>

// Export layout: magic, version, geometry count, then each geometry (kind, byte count, bytes padded
// to 8), then the image size and the image.
#define B3_SNAPSHOT_EXPORT_MAGIC 0x58534E42u
#define B3_SNAPSHOT_EXPORT_VERSION 1u

typedef struct b3SnapshotGeometry
{
	b3GeometryKind kind;
	int byteCount;
	const void* data;
	bool owned;
} b3SnapshotGeometry;

#define NAME b3GeometryIndexMap
#define KEY_TY uint64_t
#define VAL_TY uint32_t
#define HASH_FN vt_hash_integer
#define CMPR_FN vt_cmpr_integer
#define MALLOC_FN b3Alloc
#define FREE_FN b3Free
#include "verstable.h"

struct b3Snapshot
{
	b3RecBuffer image;

	b3SnapshotGeometry* geometry;
	int geometryCount;
	int geometryCapacity;

	// Geometry address to index, so each blob is listed once without reading its bytes
	b3GeometryIndexMap indices;

	// The world whose hull database holds a reference for each hull listed. Null after an import.
	b3WorldId hullWorldId;
	b3World* savingWorld;
};

static void b3ReleaseGeometry( b3Snapshot* snapshot )
{
	bool holdsHulls = B3_IS_NON_NULL( snapshot->hullWorldId ) && b3World_IsValid( snapshot->hullWorldId );
	b3World* hullWorld = holdsHulls ? b3GetWorldFromId( snapshot->hullWorldId ) : NULL;

	for ( int i = 0; i < snapshot->geometryCount; ++i )
	{
		b3SnapshotGeometry* geometry = snapshot->geometry + i;
		if ( geometry->owned )
		{
			b3Free( (void*)geometry->data, (size_t)geometry->byteCount );
		}
		else if ( geometry->kind == b3_geometryHull && hullWorld != NULL )
		{
			b3RemoveHullFromDatabase( hullWorld, geometry->data );
		}
	}

	snapshot->geometryCount = 0;
	snapshot->hullWorldId = b3_nullWorldId;
	b3GeometryIndexMap_clear( &snapshot->indices );
}

static int b3AddSnapshotGeometry( b3Snapshot* snapshot, b3GeometryKind kind, const void* data, int byteCount,
								  bool owned )
{
	if ( snapshot->geometryCount == snapshot->geometryCapacity )
	{
		int newCapacity = snapshot->geometryCapacity < 16 ? 16 : 2 * snapshot->geometryCapacity;
		snapshot->geometry = B3_GROW( snapshot->geometry, snapshot->geometryCapacity, newCapacity );
		snapshot->geometryCapacity = newCapacity;
	}

	int index = snapshot->geometryCount;
	snapshot->geometry[index] = (b3SnapshotGeometry){ kind, byteCount, data, owned };
	snapshot->geometryCount += 1;
	return index;
}

static uint32_t b3InternByAddress( void* context, b3GeometryKind kind, const void* data, int byteCount )
{
	b3Snapshot* snapshot = context;
	uint64_t key = (uint64_t)(uintptr_t)data;

	b3GeometryIndexMap_itr itr = b3GeometryIndexMap_get( &snapshot->indices, key );
	if ( b3GeometryIndexMap_is_end( itr ) == false )
	{
		return itr.data->val;
	}

	if ( kind == b3_geometryHull )
	{
		// The shape's hull is the database's own copy, so this only bumps its reference count.
		const b3HullData* held = b3AddHullToDatabase( snapshot->savingWorld, data );
		B3_ASSERT( held == data );
		B3_UNUSED( held );
	}

	uint32_t index = (uint32_t)b3AddSnapshotGeometry( snapshot, kind, data, byteCount, false );
	b3GeometryIndexMap_insert( &snapshot->indices, key, index );
	return index;
}

b3Snapshot* b3CreateSnapshot( void )
{
	b3Snapshot* snapshot = b3AllocZero( sizeof( b3Snapshot ) );
	b3GeometryIndexMap_init( &snapshot->indices );
	snapshot->hullWorldId = b3_nullWorldId;
	return snapshot;
}

void b3DestroySnapshot( b3Snapshot* snapshot )
{
	if ( snapshot == NULL )
	{
		return;
	}

	b3ReleaseGeometry( snapshot );
	b3GeometryIndexMap_cleanup( &snapshot->indices );
	if ( snapshot->geometry != NULL )
	{
		b3Free( snapshot->geometry, (size_t)snapshot->geometryCapacity * sizeof( b3SnapshotGeometry ) );
	}
	b3RecBufFree( &snapshot->image );
	b3Free( snapshot, sizeof( b3Snapshot ) );
}

bool b3World_SaveSnapshot( b3WorldId worldId, b3Snapshot* snapshot )
{
	b3World* world = b3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return false;
	}

	// Hulls the world still uses are held by its shapes, so releasing first frees only hulls this
	// save won't list.
	b3ReleaseGeometry( snapshot );

	snapshot->image.size = 0;
	snapshot->hullWorldId = worldId;
	snapshot->savingWorld = world;

	b3SnapshotWriter writer = { b3InternByAddress, snapshot, true };
	b3SerializeWorldWith( world, &snapshot->image, &writer );

	snapshot->savingWorld = NULL;
	return true;
}

static bool b3LoadImage( b3WorldId worldId, b3World* world, const b3Snapshot* snapshot, const uint8_t* image,
						 int imageSize )
{
	b3RecReader reader;
	memset( &reader, 0, sizeof( reader ) );
	reader.ok = true;
	reader.replayWorldId = worldId;

	b3RegistrySlot* slots = NULL;
	if ( snapshot->geometryCount > 0 )
	{
		slots = b3Alloc( (size_t)snapshot->geometryCount * sizeof( b3RegistrySlot ) );
		for ( int i = 0; i < snapshot->geometryCount; ++i )
		{
			const b3SnapshotGeometry* geometry = snapshot->geometry + i;
			slots[i].kind = geometry->kind;
			slots[i].byteCount = geometry->byteCount;
			slots[i].bytes = (uint8_t*)geometry->data;
		}
	}
	reader.slots = slots;
	reader.slotCount = snapshot->geometryCount;

	bool ok = b3DeserializeIntoShell( image, imageSize, world, &reader );

	if ( slots != NULL )
	{
		b3Free( slots, (size_t)snapshot->geometryCount * sizeof( b3RegistrySlot ) );
	}
	return ok;
}

bool b3World_LoadSnapshot( b3WorldId worldId, const b3Snapshot* snapshot )
{
	b3World* world = b3GetUnlockedWorldFromId( worldId );
	if ( world == NULL || snapshot->image.size == 0 )
	{
		return false;
	}
	return b3LoadImage( worldId, world, snapshot, snapshot->image.data, snapshot->image.size );
}

int b3Snapshot_GetByteCount( const b3Snapshot* snapshot )
{
	return snapshot->image.capacity + snapshot->geometryCapacity * (int)sizeof( b3SnapshotGeometry );
}

static int b3PadTo8( int n )
{
	return ( n + 7 ) & ~7;
}

static void b3WriteU32( uint8_t* buffer, int* cursor, uint32_t value )
{
	memcpy( buffer + *cursor, &value, sizeof( value ) );
	*cursor += (int)sizeof( value );
}

// Bytes before the image: magic, version, geometry count, each geometry, then the image size.
static int b3ExportPrefixSize( const b3Snapshot* snapshot )
{
	int size = 3 * (int)sizeof( uint32_t );
	for ( int i = 0; i < snapshot->geometryCount; ++i )
	{
		size += 2 * (int)sizeof( uint32_t ) + b3PadTo8( snapshot->geometry[i].byteCount );
	}
	return size + (int)sizeof( uint32_t );
}

static int b3WriteExportPrefix( const b3Snapshot* snapshot, uint8_t* out, int imageSize )
{
	int cursor = 0;
	b3WriteU32( out, &cursor, B3_SNAPSHOT_EXPORT_MAGIC );
	b3WriteU32( out, &cursor, B3_SNAPSHOT_EXPORT_VERSION );
	b3WriteU32( out, &cursor, (uint32_t)snapshot->geometryCount );
	for ( int i = 0; i < snapshot->geometryCount; ++i )
	{
		const b3SnapshotGeometry* geometry = snapshot->geometry + i;
		b3WriteU32( out, &cursor, (uint32_t)geometry->kind );
		b3WriteU32( out, &cursor, (uint32_t)geometry->byteCount );
		memcpy( out + cursor, geometry->data, (size_t)geometry->byteCount );
		int padded = b3PadTo8( geometry->byteCount );
		memset( out + cursor + geometry->byteCount, 0, (size_t)( padded - geometry->byteCount ) );
		cursor += padded;
	}
	b3WriteU32( out, &cursor, (uint32_t)imageSize );
	return cursor;
}

int b3Snapshot_Export( const b3Snapshot* snapshot, void* buffer, int capacity )
{
	int size = b3ExportPrefixSize( snapshot ) + snapshot->image.size;
	if ( buffer == NULL || capacity < size )
	{
		return size;
	}

	uint8_t* out = buffer;
	int cursor = b3WriteExportPrefix( snapshot, out, snapshot->image.size );
	if ( snapshot->image.size > 0 )
	{
		memcpy( out + cursor, snapshot->image.data, (size_t)snapshot->image.size );
	}
	cursor += snapshot->image.size;
	B3_ASSERT( cursor == size );
	return size;
}

// Lists geometry by address like b3InternByAddress, without hull references: the geometry is
// copied out before b3World_ExportSnapshot returns.
static uint32_t b3InternForExport( void* context, b3GeometryKind kind, const void* data, int byteCount )
{
	b3Snapshot* list = context;
	uint64_t key = (uint64_t)(uintptr_t)data;

	b3GeometryIndexMap_itr itr = b3GeometryIndexMap_get( &list->indices, key );
	if ( b3GeometryIndexMap_is_end( itr ) == false )
	{
		return itr.data->val;
	}

	uint32_t index = (uint32_t)b3AddSnapshotGeometry( list, kind, data, byteCount, false );
	b3GeometryIndexMap_insert( &list->indices, key, index );
	return index;
}

int b3World_ExportSnapshot( b3WorldId worldId, void* buffer, int capacity )
{
	b3World* world = b3GetUnlockedWorldFromId( worldId );
	if ( world == NULL )
	{
		return 0;
	}

	// The geometry precedes the image, so a counting pass lists it and sizes the image first. The
	// writing pass interns into the same list, so it writes the same ids.
	b3Snapshot list = { 0 };
	b3GeometryIndexMap_init( &list.indices );
	b3SnapshotWriter writer = { b3InternForExport, &list, true };
	b3RecBuffer counter = { 0 };
	counter.countOnly = true;
	b3SerializeWorldWith( world, &counter, &writer );

	int prefixSize = b3ExportPrefixSize( &list );
	int size = prefixSize + counter.size;
	if ( buffer != NULL && capacity >= size )
	{
		uint8_t* out = buffer;
		int cursor = b3WriteExportPrefix( &list, out, counter.size );
		B3_ASSERT( cursor == prefixSize );
		b3RecBuffer image = { 0 };
		image.data = out + cursor;
		image.capacity = counter.size;
		image.fixed = true;
		b3SerializeWorldWith( world, &image, &writer );
		B3_ASSERT( image.size == counter.size );
	}

	b3GeometryIndexMap_cleanup( &list.indices );
	if ( list.geometry != NULL )
	{
		b3Free( list.geometry, (size_t)list.geometryCapacity * sizeof( b3SnapshotGeometry ) );
	}
	return size;
}

static bool b3ReadU32( const uint8_t* data, int size, int* cursor, uint32_t* value )
{
	if ( size - *cursor < (int)sizeof( uint32_t ) )
	{
		return false;
	}
	memcpy( value, data + *cursor, sizeof( uint32_t ) );
	*cursor += (int)sizeof( uint32_t );
	return true;
}

// Each geometry blob records its own size; an imported one must agree with its declared size.
static bool b3GeometryMatchesSize( b3GeometryKind kind, const void* data, int byteCount )
{
	switch ( kind )
	{
		case b3_geometryHull:
			return byteCount >= (int)sizeof( b3HullData ) && ( (const b3HullData*)data )->byteCount == byteCount;
		case b3_geometryMesh:
			return byteCount >= (int)sizeof( b3MeshData ) && ( (const b3MeshData*)data )->byteCount == byteCount;
		case b3_geometryHeightField:
			return byteCount >= (int)sizeof( b3HeightFieldData ) &&
				   ( (const b3HeightFieldData*)data )->byteCount == byteCount;
		case b3_geometryCompound:
			return byteCount >= (int)sizeof( b3CompoundData ) &&
				   ( (const b3CompoundData*)data )->byteCount == byteCount;
	}
	return false;
}

// Copies the exported geometry into the snapshot and finds the image, which stays in data.
static bool b3ImportGeometry( b3Snapshot* snapshot, const void* data, int size, int* imageOffset )
{
	b3ReleaseGeometry( snapshot );
	snapshot->image.size = 0;

	const uint8_t* in = data;
	int cursor = 0;
	uint32_t magic, version, geometryCount;
	if ( in == NULL || b3ReadU32( in, size, &cursor, &magic ) == false || magic != B3_SNAPSHOT_EXPORT_MAGIC ||
		 b3ReadU32( in, size, &cursor, &version ) == false || version != B3_SNAPSHOT_EXPORT_VERSION ||
		 b3ReadU32( in, size, &cursor, &geometryCount ) == false )
	{
		return false;
	}

	for ( uint32_t i = 0; i < geometryCount; ++i )
	{
		uint32_t kind, byteCount;
		if ( b3ReadU32( in, size, &cursor, &kind ) == false || b3ReadU32( in, size, &cursor, &byteCount ) == false ||
			 kind > (uint32_t)b3_geometryCompound || byteCount == 0 || byteCount > (uint32_t)( size - cursor ) ||
			 b3PadTo8( (int)byteCount ) > size - cursor )
		{
			b3ReleaseGeometry( snapshot );
			return false;
		}

		void* copy = b3Alloc( byteCount );
		memcpy( copy, in + cursor, byteCount );
		cursor += b3PadTo8( (int)byteCount );
		b3AddSnapshotGeometry( snapshot, (b3GeometryKind)kind, copy, (int)byteCount, true );

		if ( b3GeometryMatchesSize( (b3GeometryKind)kind, copy, (int)byteCount ) == false )
		{
			b3ReleaseGeometry( snapshot );
			return false;
		}
	}

	uint32_t imageSize;
	if ( b3ReadU32( in, size, &cursor, &imageSize ) == false || imageSize != (uint32_t)( size - cursor ) )
	{
		b3ReleaseGeometry( snapshot );
		return false;
	}

	*imageOffset = cursor;
	return true;
}

bool b3Snapshot_Import( b3Snapshot* snapshot, const void* data, int size )
{
	int imageOffset;
	if ( b3ImportGeometry( snapshot, data, size, &imageOffset ) == false )
	{
		return false;
	}
	b3RecBufAppend( &snapshot->image, (const uint8_t*)data + imageOffset, size - imageOffset );
	return true;
}

bool b3World_ImportSnapshot( b3WorldId worldId, b3Snapshot* geometry, const void* data, int size )
{
	b3World* world = b3GetUnlockedWorldFromId( worldId );
	int imageOffset;
	if ( world == NULL || b3ImportGeometry( geometry, data, size, &imageOffset ) == false || imageOffset == size )
	{
		return false;
	}
	return b3LoadImage( worldId, world, geometry, (const uint8_t*)data + imageOffset, size - imageOffset );
}
