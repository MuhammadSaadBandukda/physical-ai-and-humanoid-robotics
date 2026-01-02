import React from 'react';
import clsx from 'clsx';
import Link from '@docusaurus/Link';
import styles from './styles.module.css';
import { ChatSource } from '@site/src/lib/apiClient';

interface ChatMessageProps {
  message: {
    role: 'user' | 'bot';
    content: string;
    sources?: ChatSource[];
  };
}

const formatSourceUrl = (relativePath?: string): string => {
  if (!relativePath) return '#';
  // 1. Normalize slashes
  let path = relativePath.replace(/\\/g, '/');
  // 2. Remove extension
  path = path.replace(/\.mdx?$/, '');
  // 3. Prepend docs/
  return `/docs/${path}`;
};

const ChatMessage: React.FC<ChatMessageProps> = ({ message }) => {
  const isUser = message.role === 'user';

  return (
    <div className={clsx(styles.message, isUser ? styles.userMessage : styles.botMessage)}>
      <div className={styles.messageContent}>
        {message.content.split('\n').map((line, i) => (
          <React.Fragment key={i}>
            {line}
            <br />
          </React.Fragment>
        ))}
      </div>

      {!isUser && message.sources && message.sources.length > 0 && (
        <div className={styles.citationList}>
          <span className={styles.citationTitle}>Sources:</span>
          {message.sources.map((source, index) => (
            <Link
              key={index}
              to={formatSourceUrl(source.relative_path)}
              className={styles.citationLink}
            >
              {source.title} ({source.module})
            </Link>
          ))}
        </div>
      )}
    </div>
  );
};

export default ChatMessage;
