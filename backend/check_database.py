"""Check all data in Neon PostgreSQL database."""
import asyncio
import asyncpg
import os
from dotenv import load_dotenv
from pathlib import Path
import json

# Load environment variables
load_dotenv(Path(__file__).parent.parent / '.env')

async def check_database():
    """Connect to Neon and display all data."""
    # Clean URL (remove query parameters)
    db_url = os.getenv('DATABASE_URL').split('?')[0]

    print("=" * 80)
    print("NEON DATABASE CONTENTS")
    print("=" * 80)

    conn = await asyncpg.connect(db_url)

    # 1. Check Users
    print("\n[USERS TABLE]")
    print("-" * 80)
    users = await conn.fetch("SELECT * FROM users ORDER BY created_at DESC")
    if users:
        for user in users:
            print(f"  ID: {user['id']}")
            print(f"  Email: {user['email']}")
            print(f"  Name: {user['name']}")
            print(f"  Hardware Profile: {user['hardware_profile']}")
            print(f"  Created: {user['created_at']}")
            print("-" * 80)
    else:
        print("  (No users found)")

    # 2. Check Sessions
    print("\n[SESSIONS TABLE]")
    print("-" * 80)
    sessions = await conn.fetch("SELECT * FROM sessions ORDER BY created_at DESC LIMIT 10")
    if sessions:
        for session in sessions:
            print(f"  Session ID: {session['id']}")
            print(f"  User ID: {session['user_id']}")
            print(f"  Expires: {session['expires_at']}")
            print(f"  IP: {session['ip_address']}")
            print(f"  Created: {session['created_at']}")
            print("-" * 80)
    else:
        print("  (No sessions found)")

    # 3. Check Accounts
    print("\n[ACCOUNTS TABLE]")
    print("-" * 80)
    accounts = await conn.fetch("SELECT id, user_id, account_id, provider_id, created_at FROM accounts")
    if accounts:
        for account in accounts:
            print(f"  Account ID: {account['id']}")
            print(f"  User ID: {account['user_id']}")
            print(f"  Email: {account['account_id']}")
            print(f"  Provider: {account['provider_id']}")
            print(f"  Created: {account['created_at']}")
            print("-" * 80)
    else:
        print("  (No accounts found)")

    # 4. Check Chat History
    print("\n[CHAT HISTORY TABLE]")
    print("-" * 80)
    chats = await conn.fetch("SELECT * FROM chat_history ORDER BY created_at DESC LIMIT 10")
    if chats:
        for chat in chats:
            print(f"  Chat ID: {chat['id']}")
            print(f"  User ID: {chat['user_id']}")
            print(f"  Query: {chat['query'][:100]}...")
            print(f"  Response: {chat['response'][:100]}...")
            if chat['sources']:
                print(f"  Sources: {len(chat['sources'])} sources")
            print(f"  Created: {chat['created_at']}")
            print("-" * 80)
    else:
        print("  (No chat history found)")

    # 5. Summary Statistics
    print("\n[SUMMARY]")
    print("-" * 80)
    total_users = await conn.fetchval("SELECT COUNT(*) FROM users")
    total_sessions = await conn.fetchval("SELECT COUNT(*) FROM sessions")
    total_accounts = await conn.fetchval("SELECT COUNT(*) FROM accounts")
    total_chats = await conn.fetchval("SELECT COUNT(*) FROM chat_history")

    print(f"  Total Users: {total_users}")
    print(f"  Total Sessions: {total_sessions}")
    print(f"  Total Accounts: {total_accounts}")
    print(f"  Total Chat Messages: {total_chats}")
    print("=" * 80)

    await conn.close()

if __name__ == "__main__":
    asyncio.run(check_database())
