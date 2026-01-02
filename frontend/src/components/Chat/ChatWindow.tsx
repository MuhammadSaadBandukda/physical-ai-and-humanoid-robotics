import React, { useState, useRef, useEffect } from 'react';
import clsx from 'clsx';
import { useAuth } from '@site/src/context/AuthContext';
import { chatApi, ChatSource } from '@site/src/lib/apiClient';
import ChatMessage from './ChatMessage';
import LoginModal from '../Auth/LoginModal';
import SignupModal from '../Auth/SignupModal';
import styles from './styles.module.css';

interface ChatWindowProps {
  onClose: () => void;
}

interface Message {
  role: 'user' | 'bot';
  content: string;
  sources?: ChatSource[];
}

const ChatWindow: React.FC<ChatWindowProps> = ({ onClose }) => {
  const { user } = useAuth();
  const [messages, setMessages] = useState<Message[]>([
    {
      role: 'bot',
      content: 'Hello! I am your Course TA. Ask me anything about the textbook content.',
    },
  ]);
  const [input, setInput] = useState('');
  const [isLoading, setIsLoading] = useState(false);
  const messagesEndRef = useRef<HTMLDivElement>(null);

  // Auth modals state for "Login to Chat" feature
  const [showLoginModal, setShowLoginModal] = useState(false);
  const [showSignupModal, setShowSignupModal] = useState(false);

  const scrollToBottom = () => {
    messagesEndRef.current?.scrollIntoView({ behavior: 'smooth' });
  };

  useEffect(() => {
    scrollToBottom();
  }, [messages, isLoading]);

  const handleSend = async (e?: React.FormEvent) => {
    e?.preventDefault();
    if (!input.trim() || isLoading) return;

    if (!user) {
      setShowLoginModal(true);
      return;
    }

    const userQuery = input.trim();
    setInput('');
    setMessages((prev) => [...prev, { role: 'user', content: userQuery }]);
    setIsLoading(true);

    try {
      const response = await chatApi.ask(userQuery);
      setMessages((prev) => [
        ...prev,
        {
          role: 'bot',
          content: response.answer,
          sources: response.sources,
        },
      ]);
    } catch (error) {
      console.error('Chat error:', error);
      setMessages((prev) => [
        ...prev,
        {
          role: 'bot',
          content: 'Sorry, I encountered an error while processing your request. Please try again.',
        },
      ]);
    } finally {
      setIsLoading(false);
    }
  };

  const handleSwitchToSignup = () => {
    setShowLoginModal(false);
    setShowSignupModal(true);
  };

  const handleSwitchToLogin = () => {
    setShowSignupModal(false);
    setShowLoginModal(true);
  };

  return (
    <div className={styles.chatWindow}>
      <div className={styles.header}>
        <h3 className={styles.title}>Course TA (RAG)</h3>
        <button className={styles.closeButton} onClick={onClose} aria-label="Close chat">
          ✕
        </button>
      </div>

      <div className={styles.messageList}>
        {messages.map((msg, idx) => (
          <ChatMessage key={idx} message={msg} />
        ))}
        {isLoading && (
          <div className={clsx(styles.message, styles.botMessage)}>
            <div className={styles.typingIndicator}>
              <div className={styles.dot}></div>
              <div className={styles.dot}></div>
              <div className={styles.dot}></div>
            </div>
          </div>
        )}
        <div ref={messagesEndRef} />
      </div>

      {user ? (
        <form className={styles.inputArea} onSubmit={handleSend}>
          <input
            type="text"
            className={styles.input}
            placeholder="Ask a question..."
            value={input}
            onChange={(e) => setInput(e.target.value)}
            disabled={isLoading}
          />
          <button
            type="submit"
            className={styles.sendButton}
            disabled={isLoading || !input.trim()}
            aria-label="Send"
          >
            <svg viewBox="0 0 24 24" width="24" height="24" fill="currentColor">
              <path d="M2.01 21L23 12 2.01 3 2 10l15 2-15 2z" />
            </svg>
          </button>
        </form>
      ) : (
        <div className={styles.authPrompt}>
          <p>Please login to chat with the course assistant.</p>
          <button className={styles.loginLink} onClick={() => setShowLoginModal(true)}>
            Login to Chat
          </button>
        </div>
      )}

      {/* Auth Modals (Local instance) */}
      <LoginModal
        isOpen={showLoginModal}
        onClose={() => setShowLoginModal(false)}
        onSwitchToSignup={handleSwitchToSignup}
      />
      <SignupModal
        isOpen={showSignupModal}
        onClose={() => setShowSignupModal(false)}
        onSwitchToLogin={handleSwitchToLogin}
      />
    </div>
  );
};

export default ChatWindow;
