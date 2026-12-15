// SPDX-FileCopyrightText: 2026 Ryan Chew
// SPDX-License-Identifier: MIT

#include "test_macros.h"

#include "box3d/box3d.h"
#include "box3d/collision.h"

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define SNAP_BOX_COUNT 12
#define SNAP_BODY_COUNT ( SNAP_BOX_COUNT + 2 )
#define SNAP_STEP_COUNT 60

typedef struct SnapScene
{
	b3WorldId worldId;
	b3MeshData* groundMesh;
	b3BodyId bodies[SNAP_BODY_COUNT];
	b3JointId jointId;
} SnapScene;

typedef struct SnapBodyState
{
	b3Pos position;
	b3Quat rotation;
	b3Vec3 linearVelocity;
	b3Vec3 angularVelocity;
	bool awake;
} SnapBodyState;

static void* SnapUserData( int index )
{
	return (void*)(uintptr_t)( 0x1000 + index );
}

// A mesh floor, a stack of boxes sharing one hull, a hinged pair, a sphere and a box with a hull
// of its own, so a snapshot covers every geometry path a level uses.
static SnapScene CreateSnapScene( b3MeshData* groundMesh )
{
	SnapScene scene = { 0 };
	b3WorldDef worldDef = b3DefaultWorldDef();
	scene.worldId = b3CreateWorld( &worldDef );
	scene.groundMesh = groundMesh;

	b3BodyDef groundDef = b3DefaultBodyDef();
	b3BodyId groundId = b3CreateBody( scene.worldId, &groundDef );
	b3ShapeDef groundShapeDef = b3DefaultShapeDef();
	b3CreateMeshShape( groundId, &groundShapeDef, groundMesh, b3Vec3_one );

	b3BoxHull box = b3MakeBoxHull( 0.5f, 0.5f, 0.5f );
	for ( int i = 0; i < SNAP_BOX_COUNT; ++i )
	{
		b3BodyDef bodyDef = b3DefaultBodyDef();
		bodyDef.type = b3_dynamicBody;
		bodyDef.position = (b3Pos){ 0.1f * (float)( i % 3 ), 0.5f + 1.05f * (float)i, 0.05f * (float)( i % 2 ) };
		bodyDef.userData = SnapUserData( i );
		scene.bodies[i] = b3CreateBody( scene.worldId, &bodyDef );
		b3ShapeDef shapeDef = b3DefaultShapeDef();
		shapeDef.userData = SnapUserData( 100 + i );
		b3CreateHullShape( scene.bodies[i], &shapeDef, &box.base );
	}

	b3RevoluteJointDef jointDef = b3DefaultRevoluteJointDef();
	jointDef.base.bodyIdA = scene.bodies[SNAP_BOX_COUNT - 2];
	jointDef.base.bodyIdB = scene.bodies[SNAP_BOX_COUNT - 1];
	jointDef.base.localFrameA = b3Transform_identity;
	jointDef.base.localFrameA.p = (b3Vec3){ 0.5f, 0.5f, 0.0f };
	jointDef.base.localFrameB = b3Transform_identity;
	jointDef.base.localFrameB.p = (b3Vec3){ 0.5f, -0.5f, 0.0f };
	jointDef.base.userData = SnapUserData( 200 );
	scene.jointId = b3CreateRevoluteJoint( scene.worldId, &jointDef );

	b3BodyDef sphereDef = b3DefaultBodyDef();
	sphereDef.type = b3_dynamicBody;
	sphereDef.position = (b3Pos){ 3.0f, 4.0f, 0.0f };
	sphereDef.linearVelocity = (b3Vec3){ -6.0f, 0.0f, 0.0f };
	sphereDef.userData = SnapUserData( SNAP_BOX_COUNT );
	scene.bodies[SNAP_BOX_COUNT] = b3CreateBody( scene.worldId, &sphereDef );
	b3Sphere sphere = { { 0.0f, 0.0f, 0.0f }, 0.4f };
	b3ShapeDef sphereShapeDef = b3DefaultShapeDef();
	b3CreateSphereShape( scene.bodies[SNAP_BOX_COUNT], &sphereShapeDef, &sphere );

	b3BoxHull uniqueBox = b3MakeBoxHull( 0.3f, 0.7f, 0.4f );
	b3BodyDef uniqueDef = b3DefaultBodyDef();
	uniqueDef.type = b3_dynamicBody;
	uniqueDef.position = (b3Pos){ -2.0f, 2.0f, 1.0f };
	uniqueDef.userData = SnapUserData( SNAP_BOX_COUNT + 1 );
	scene.bodies[SNAP_BOX_COUNT + 1] = b3CreateBody( scene.worldId, &uniqueDef );
	b3ShapeDef uniqueShapeDef = b3DefaultShapeDef();
	b3CreateHullShape( scene.bodies[SNAP_BOX_COUNT + 1], &uniqueShapeDef, &uniqueBox.base );

	return scene;
}

static void StepSnapScene( b3WorldId worldId, int stepCount )
{
	for ( int i = 0; i < stepCount; ++i )
	{
		b3World_Step( worldId, 1.0f / 60.0f, 4 );
	}
}

// Steps and records every body's state after each step, so two runs compare bit for bit.
static void RecordSnapRun( const SnapScene* scene, SnapBodyState* states, int stepCount )
{
	memset( states, 0, (size_t)stepCount * SNAP_BODY_COUNT * sizeof( SnapBodyState ) );
	for ( int step = 0; step < stepCount; ++step )
	{
		b3World_Step( scene->worldId, 1.0f / 60.0f, 4 );
		for ( int i = 0; i < SNAP_BODY_COUNT; ++i )
		{
			SnapBodyState* state = states + step * SNAP_BODY_COUNT + i;
			state->position = b3Body_GetPosition( scene->bodies[i] );
			state->rotation = b3Body_GetRotation( scene->bodies[i] );
			state->linearVelocity = b3Body_GetLinearVelocity( scene->bodies[i] );
			state->angularVelocity = b3Body_GetAngularVelocity( scene->bodies[i] );
			state->awake = b3Body_IsAwake( scene->bodies[i] );
		}
	}
}

static SnapBodyState* AllocStates( void )
{
	return malloc( (size_t)SNAP_STEP_COUNT * SNAP_BODY_COUNT * sizeof( SnapBodyState ) );
}

static bool SameStates( const SnapBodyState* a, const SnapBodyState* b )
{
	return memcmp( a, b, (size_t)SNAP_STEP_COUNT * SNAP_BODY_COUNT * sizeof( SnapBodyState ) ) == 0;
}

static void* ExportSnapshot( const b3Snapshot* snapshot, int* size )
{
	*size = b3Snapshot_Export( snapshot, NULL, 0 );
	void* bytes = malloc( (size_t)*size );
	int written = b3Snapshot_Export( snapshot, bytes, *size );
	if ( written != *size )
	{
		free( bytes );
		return NULL;
	}
	return bytes;
}

// Loading a snapshot and stepping again gives exactly the run that never stopped.
static int LoadedRunMatches( void )
{
	b3MeshData* mesh = b3CreateGridMesh( 20, 20, 1.0f, 1, true );
	SnapScene scene = CreateSnapScene( mesh );
	StepSnapScene( scene.worldId, 30 );

	b3Snapshot* snapshot = b3CreateSnapshot();
	ENSURE( b3World_SaveSnapshot( scene.worldId, snapshot ) );
	ENSURE( b3Snapshot_GetByteCount( snapshot ) > 0 );

	SnapBodyState* first = AllocStates();
	SnapBodyState* second = AllocStates();
	RecordSnapRun( &scene, first, SNAP_STEP_COUNT );

	ENSURE( b3World_LoadSnapshot( scene.worldId, snapshot ) );
	RecordSnapRun( &scene, second, SNAP_STEP_COUNT );
	ENSURE( SameStates( first, second ) );

	for ( int i = 0; i < SNAP_BODY_COUNT; ++i )
	{
		ENSURE( b3Body_GetUserData( scene.bodies[i] ) == SnapUserData( i ) );
	}
	b3ShapeId shapeId;
	ENSURE( b3Body_GetShapes( scene.bodies[0], &shapeId, 1 ) == 1 );
	ENSURE( b3Shape_GetUserData( shapeId ) == SnapUserData( 100 ) );
	ENSURE( b3Joint_GetUserData( scene.jointId ) == SnapUserData( 200 ) );

	free( first );
	free( second );
	b3DestroySnapshot( snapshot );
	b3DestroyWorld( scene.worldId );
	b3DestroyMesh( mesh );
	return 0;
}

// Saving, loading and saving again exports the same bytes.
static int SaveLoadSaveSameBytes( void )
{
	b3MeshData* mesh = b3CreateGridMesh( 20, 20, 1.0f, 1, true );
	SnapScene scene = CreateSnapScene( mesh );
	StepSnapScene( scene.worldId, 45 );

	b3Snapshot* snapshot = b3CreateSnapshot();
	ENSURE( b3World_SaveSnapshot( scene.worldId, snapshot ) );
	int size1;
	void* bytes1 = ExportSnapshot( snapshot, &size1 );
	ENSURE( bytes1 != NULL );

	StepSnapScene( scene.worldId, 20 );
	ENSURE( b3World_LoadSnapshot( scene.worldId, snapshot ) );
	ENSURE( b3World_SaveSnapshot( scene.worldId, snapshot ) );
	int size2;
	void* bytes2 = ExportSnapshot( snapshot, &size2 );
	ENSURE( bytes2 != NULL );

	ENSURE( size1 == size2 );
	ENSURE( memcmp( bytes1, bytes2, (size_t)size1 ) == 0 );

	free( bytes1 );
	free( bytes2 );
	b3DestroySnapshot( snapshot );
	b3DestroyWorld( scene.worldId );
	b3DestroyMesh( mesh );
	return 0;
}

// A hull only a destroyed body used is kept alive by the snapshot, and loading brings the body back.
static int DestroyedHullComesBack( void )
{
	b3MeshData* mesh = b3CreateGridMesh( 20, 20, 1.0f, 1, true );
	SnapScene scene = CreateSnapScene( mesh );
	StepSnapScene( scene.worldId, 10 );

	b3Snapshot* snapshot = b3CreateSnapshot();
	ENSURE( b3World_SaveSnapshot( scene.worldId, snapshot ) );

	SnapBodyState* first = AllocStates();
	SnapBodyState* second = AllocStates();
	RecordSnapRun( &scene, first, SNAP_STEP_COUNT );

	ENSURE( b3World_LoadSnapshot( scene.worldId, snapshot ) );
	b3BodyId uniqueId = scene.bodies[SNAP_BOX_COUNT + 1];
	b3DestroyBody( uniqueId );
	ENSURE( b3Body_IsValid( uniqueId ) == false );
	StepSnapScene( scene.worldId, 5 );

	ENSURE( b3World_LoadSnapshot( scene.worldId, snapshot ) );
	ENSURE( b3Body_IsValid( uniqueId ) );
	RecordSnapRun( &scene, second, SNAP_STEP_COUNT );
	ENSURE( SameStates( first, second ) );

	free( first );
	free( second );
	b3DestroySnapshot( snapshot );
	b3DestroyWorld( scene.worldId );
	b3DestroyMesh( mesh );
	return 0;
}

// Exported bytes imported into another snapshot load into a new world that saves the same bytes
// and continues identically.
static int ImportIntoNewWorld( void )
{
	b3MeshData* mesh = b3CreateGridMesh( 20, 20, 1.0f, 1, true );
	SnapScene scene = CreateSnapScene( mesh );
	StepSnapScene( scene.worldId, 30 );

	b3Snapshot* snapshot = b3CreateSnapshot();
	ENSURE( b3World_SaveSnapshot( scene.worldId, snapshot ) );
	int size;
	void* bytes = ExportSnapshot( snapshot, &size );
	ENSURE( bytes != NULL );

	SnapBodyState* first = AllocStates();
	SnapBodyState* second = AllocStates();
	RecordSnapRun( &scene, first, SNAP_STEP_COUNT );

	b3Snapshot* imported = b3CreateSnapshot();
	ENSURE( b3Snapshot_Import( imported, bytes, size ) );

	b3WorldDef worldDef = b3DefaultWorldDef();
	SnapScene copy = scene;
	copy.worldId = b3CreateWorld( &worldDef );
	ENSURE( b3World_LoadSnapshot( copy.worldId, imported ) );

	b3Snapshot* resaved = b3CreateSnapshot();
	ENSURE( b3World_SaveSnapshot( copy.worldId, resaved ) );
	int resavedSize;
	void* resavedBytes = ExportSnapshot( resaved, &resavedSize );
	ENSURE( resavedBytes != NULL );
	ENSURE( resavedSize == size );
	ENSURE( memcmp( resavedBytes, bytes, (size_t)size ) == 0 );
	free( resavedBytes );
	b3DestroySnapshot( resaved );

	for ( int i = 0; i < SNAP_BODY_COUNT; ++i )
	{
		copy.bodies[i].world0 = (uint16_t)( copy.worldId.index1 - 1 );
	}
	RecordSnapRun( &copy, second, SNAP_STEP_COUNT );
	ENSURE( SameStates( first, second ) );

	b3DestroyWorld( copy.worldId );
	b3DestroySnapshot( imported );
	free( first );
	free( second );
	free( bytes );
	b3DestroySnapshot( snapshot );
	b3DestroyWorld( scene.worldId );
	b3DestroyMesh( mesh );
	return 0;
}

// Damaged exported bytes are refused, and an empty snapshot doesn't load.
static int RefusesBadBytes( void )
{
	b3MeshData* mesh = b3CreateGridMesh( 4, 4, 1.0f, 1, true );
	SnapScene scene = CreateSnapScene( mesh );

	b3Snapshot* empty = b3CreateSnapshot();
	ENSURE( b3World_LoadSnapshot( scene.worldId, empty ) == false );

	b3Snapshot* snapshot = b3CreateSnapshot();
	ENSURE( b3World_SaveSnapshot( scene.worldId, snapshot ) );
	int size;
	uint8_t* bytes = ExportSnapshot( snapshot, &size );
	ENSURE( bytes != NULL );

	ENSURE( b3Snapshot_Import( empty, bytes, size - 1 ) == false );
	ENSURE( b3Snapshot_Import( empty, bytes, 8 ) == false );
	bytes[0] ^= 0xFF;
	ENSURE( b3Snapshot_Import( empty, bytes, size ) == false );
	bytes[0] ^= 0xFF;
	// The first geometry's declared size
	bytes[16] ^= 0x01;
	ENSURE( b3Snapshot_Import( empty, bytes, size ) == false );
	bytes[16] ^= 0x01;
	ENSURE( b3Snapshot_Import( empty, bytes, size ) );

	free( bytes );
	b3DestroySnapshot( empty );
	b3DestroySnapshot( snapshot );
	b3DestroyWorld( scene.worldId );
	b3DestroyMesh( mesh );
	return 0;
}

// Exporting straight from the world gives the bytes of saving a snapshot and exporting it, and
// writes nothing into a buffer too small for them.
static int WorldExportMatchesSnapshotExport( void )
{
	b3MeshData* mesh = b3CreateGridMesh( 20, 20, 1.0f, 1, true );
	SnapScene scene = CreateSnapScene( mesh );
	StepSnapScene( scene.worldId, 30 );

	b3Snapshot* snapshot = b3CreateSnapshot();
	ENSURE( b3World_SaveSnapshot( scene.worldId, snapshot ) );
	int expectedSize;
	uint8_t* expected = ExportSnapshot( snapshot, &expectedSize );
	ENSURE( expected != NULL );

	int size = b3World_ExportSnapshot( scene.worldId, NULL, 0 );
	ENSURE( size == expectedSize );
	uint8_t* bytes = malloc( (size_t)size + 1 );
	memset( bytes, 0xAB, (size_t)size + 1 );
	ENSURE( b3World_ExportSnapshot( scene.worldId, bytes, size - 1 ) == size );
	ENSURE( bytes[0] == 0xAB && bytes[size - 1] == 0xAB );
	ENSURE( b3World_ExportSnapshot( scene.worldId, bytes, size ) == size );
	ENSURE( memcmp( bytes, expected, (size_t)size ) == 0 );
	ENSURE( bytes[size] == 0xAB );

	b3Snapshot* imported = b3CreateSnapshot();
	ENSURE( b3Snapshot_Import( imported, bytes, size ) );
	ENSURE( b3World_LoadSnapshot( scene.worldId, imported ) );

	free( bytes );
	free( expected );
	b3DestroySnapshot( snapshot );
	b3DestroyWorld( scene.worldId );
	b3DestroySnapshot( imported );
	b3DestroyMesh( mesh );
	return 0;
}

static int WorldImportMatchesSnapshotLoad( void )
{
	b3MeshData* mesh = b3CreateGridMesh( 20, 20, 1.0f, 1, true );
	SnapScene scene = CreateSnapScene( mesh );
	StepSnapScene( scene.worldId, 30 );

	int size = b3World_ExportSnapshot( scene.worldId, NULL, 0 );
	uint8_t* bytes = malloc( (size_t)size );
	ENSURE( b3World_ExportSnapshot( scene.worldId, bytes, size ) == size );

	b3Snapshot* loadedSnapshot = b3CreateSnapshot();
	ENSURE( b3Snapshot_Import( loadedSnapshot, bytes, size ) );
	SnapScene loaded = CreateSnapScene( mesh );
	ENSURE( b3World_LoadSnapshot( loaded.worldId, loadedSnapshot ) );

	b3Snapshot* geometry = b3CreateSnapshot();
	SnapScene imported = CreateSnapScene( mesh );
	ENSURE( b3World_ImportSnapshot( imported.worldId, geometry, bytes, size - 1 ) == false );
	ENSURE( b3World_ImportSnapshot( imported.worldId, geometry, bytes, size ) );
	memset( bytes, 0xAB, (size_t)size );
	free( bytes );

	StepSnapScene( loaded.worldId, 30 );
	StepSnapScene( imported.worldId, 30 );
	int loadedSize = b3World_ExportSnapshot( loaded.worldId, NULL, 0 );
	ENSURE( b3World_ExportSnapshot( imported.worldId, NULL, 0 ) == loadedSize );
	uint8_t* loadedBytes = malloc( (size_t)loadedSize );
	uint8_t* importedBytes = malloc( (size_t)loadedSize );
	ENSURE( b3World_ExportSnapshot( loaded.worldId, loadedBytes, loadedSize ) == loadedSize );
	ENSURE( b3World_ExportSnapshot( imported.worldId, importedBytes, loadedSize ) == loadedSize );
	ENSURE( memcmp( loadedBytes, importedBytes, (size_t)loadedSize ) == 0 );

	free( loadedBytes );
	free( importedBytes );
	b3DestroyWorld( scene.worldId );
	b3DestroyWorld( loaded.worldId );
	b3DestroyWorld( imported.worldId );
	b3DestroySnapshot( loadedSnapshot );
	b3DestroySnapshot( geometry );
	b3DestroyMesh( mesh );
	return 0;
}

int SnapshotTest( void )
{
	RUN_SUBTEST( LoadedRunMatches );
	RUN_SUBTEST( SaveLoadSaveSameBytes );
	RUN_SUBTEST( DestroyedHullComesBack );
	RUN_SUBTEST( ImportIntoNewWorld );
	RUN_SUBTEST( RefusesBadBytes );
	RUN_SUBTEST( WorldExportMatchesSnapshotExport );
	RUN_SUBTEST( WorldImportMatchesSnapshotLoad );
	return 0;
}
