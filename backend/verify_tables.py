"""Verify database tables were created successfully."""
import asyncio
import asyncpg
import os
from dotenv import load_dotenv
from pathlib import Path

# Load environment variables
load_dotenv(Path(__file__).parent.parent / '.env')

async def check_tables():
    """Connect to Neon and list all tables."""
    # Clean URL (remove query parameters)
    db_url = os.getenv('DATABASE_URL').split('?')[0]

    print("Connecting to Neon PostgreSQL...")
    conn = await asyncpg.connect(db_url)

    # List all tables in public schema
    tables = await conn.fetch("""
        SELECT table_name
        FROM information_schema.tables
        WHERE table_schema = 'public'
        ORDER BY table_name;
    """)

    print("\n[OK] Tables in Neon database:")
    for table in tables:
        print(f"  - {table['table_name']}")

    # Get column info for each table
    print("\n[OK] Table schemas:")
    for table in tables:
        table_name = table['table_name']
        columns = await conn.fetch(f"""
            SELECT column_name, data_type, is_nullable
            FROM information_schema.columns
            WHERE table_schema = 'public' AND table_name = '{table_name}'
            ORDER BY ordinal_position;
        """)

        print(f"\n  {table_name}:")
        for col in columns:
            nullable = "NULL" if col['is_nullable'] == 'YES' else "NOT NULL"
            print(f"    - {col['column_name']}: {col['data_type']} ({nullable})")

    await conn.close()
    print("\n[OK] Database verification complete!")

if __name__ == "__main__":
    asyncio.run(check_tables())
