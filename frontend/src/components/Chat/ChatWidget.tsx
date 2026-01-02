import React, { useState } from 'react';
import ChatWindow from './ChatWindow';
import styles from './styles.module.css';

const ChatWidget: React.FC = () => {
  const [isOpen, setIsOpen] = useState(false);

  return (
    <div className={styles.chatWidget}>
      {isOpen ? (
        <ChatWindow onClose={() => setIsOpen(false)} />
      ) : (
        <button
          className={styles.chatButton}
          onClick={() => setIsOpen(true)}
          aria-label="Open Chat"
        >
          <svg viewBox="0 0 24 24" width="30" height="30" fill="currentColor" className={styles.chatIcon}>
            <path d="M20 2H4c-1.1 0-2 .9-2 2v18l4-4h14c1.1 0 2-.9 2-2V4c0-1.1-.9-2-2-2zm0 14H6l-2 2V4h16v12z" />
          </svg>
        </button>
      )}
    </div>
  );
};

export default ChatWidget;
